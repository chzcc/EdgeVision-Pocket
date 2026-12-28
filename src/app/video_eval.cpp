#include "composition/framing_anchor.hpp"
#include "control/visual_servo.hpp"
#include "inference/bpu_yolo.hpp"
#include "tracking/track_eval.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace {
namespace fs = std::filesystem;
using namespace pocket;
using Clock = std::chrono::steady_clock;
using File = std::unique_ptr<std::FILE, decltype(&std::fclose)>;

constexpr int width = inference::yolo_width;
constexpr int height = inference::yolo_height;
constexpr char calibration_id[] = "nominal_imx415_fl28_640x360";
constexpr double nominal_focal_px = 322.0;
constexpr std::string_view usage = "Usage: pocket_video_eval --nv12-stream <FILE|-> --out <DIR> "
                                  "[--fps 30] [--model PATH] [--max-frames N] [--select-frame IDX]";

struct Options {
    std::string stream;
    fs::path out;
    double fps = 30;
    std::string model = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/"
                        "yolo11n_detect_bayese_640x640_nv12.bin";
    std::optional<std::uint64_t> max_frames;
    std::optional<std::uint64_t> select_frame;
};

std::uint64_t unsigned_value(std::string_view value, std::string_view option) {
    std::uint64_t number{};
    const auto* end = value.data() + value.size();
    const auto result = std::from_chars(value.data(), end, number);
    if (result.ec != std::errc{} || result.ptr != end) {
        throw std::invalid_argument("invalid integer for " + std::string(option));
    }
    return number;
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string_view option = argv[index];
        if (++index == argc || !*argv[index] || std::string_view(argv[index]).substr(0, 2) == "--") {
            throw std::invalid_argument("missing value for " + std::string(option));
        }
        const auto* value = argv[index];
        if (option == "--nv12-stream") options.stream = value;
        else if (option == "--out") options.out = value;
        else if (option == "--model") options.model = value;
        else if (option == "--max-frames") options.max_frames = unsigned_value(value, option);
        else if (option == "--select-frame") options.select_frame = unsigned_value(value, option);
        else if (option == "--fps") {
            char* end = nullptr;
            options.fps = std::strtod(value, &end);
            if (end == value || *end != '\0' || !std::isfinite(options.fps) ||
                options.fps <= 0 || options.fps > 1e9) throw std::invalid_argument("invalid --fps");
        } else {
            throw std::invalid_argument("unknown option " + std::string(option));
        }
    }
    if (options.stream.empty() || options.out.empty()) {
        throw std::invalid_argument("--nv12-stream and --out are required");
    }
    return options;
}

std::uint64_t pts_for(std::uint64_t frame, double fps) {
    const auto value = std::round(static_cast<long double>(frame) * 1e9L / fps);
    if (value >= std::ldexp(1.0L, std::numeric_limits<std::uint64_t>::digits)) {
        throw std::runtime_error("video timestamp overflow");
    }
    return static_cast<std::uint64_t>(value);
}

bool read_frame(std::FILE* source, std::vector<std::uint8_t>& bytes, std::size_t& trailing_bytes) {
    std::size_t read = 0;
    while (read < bytes.size()) {
        const auto count = std::fread(bytes.data() + read, 1, bytes.size() - read, source);
        read += count;
        if (std::ferror(source)) throw std::runtime_error("failed to read NV12 stream");
        if (read == bytes.size()) return true;
        if (std::feof(source)) {
            trailing_bytes = read;
            return false;
        }
        if (!count) throw std::runtime_error("NV12 stream read made no progress");
    }
    return true;
}

std::ofstream output_file(const fs::path& path) {
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("cannot open output " + path.string());
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << std::boolalpha << std::setprecision(12);
    return out;
}

struct EndToEndTimings {
    std::vector<double> letterbox, infer, postprocess, total;
};

void write_stats(std::ostream& out, std::vector<double>& samples) {
    if (samples.empty()) {
        out << "{\"p50\":null,\"p95\":null,\"p99\":null,\"max\":null}";
        return;
    }
    std::sort(samples.begin(), samples.end());
    const auto percentile = [&](double p) {
        return samples[static_cast<std::size_t>(std::ceil(p * samples.size())) - 1];
    };
    out << "{\"p50\":" << percentile(0.50) << ",\"p95\":" << percentile(0.95)
        << ",\"p99\":" << percentile(0.99) << ",\"max\":" << samples.back() << '}';
}

const char* state_name(tracking::SubjectState state) {
    switch (state) {
    case tracking::SubjectState::Locked: return "locked";
    case tracking::SubjectState::Hold: return "hold";
    case tracking::SubjectState::Observing: return "observing";
    }
    throw std::logic_error("invalid selector state");
}

template<class Box>
void write_box(std::ostream& out, const Box& box) {
    out << "\"class_id\":" << box.class_id << ",\"score\":" << box.score << ",\"x1\":" << box.x1
        << ",\"y1\":" << box.y1 << ",\"x2\":" << box.x2 << ",\"y2\":" << box.y2;
}

void write_frames(const fs::path& dir, const std::vector<tracking::EvalFrame>& input,
                  const std::vector<tracking::EvalTracks>& frames) {
    auto csv = output_file(dir / "tracks.csv");
    auto jsonl = output_file(dir / "detections.jsonl");
    csv << "frame_idx,pts_ms,track_id,score,x1,y1,x2,y2,locked,selector_state\n";
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const auto& frame = frames[index];
        const auto pts_ms = frame.pts_ns / 1e6;
        const auto* state = state_name(frame.selector_state);
        jsonl << "{\"frame_idx\":" << frame.frame_idx << ",\"pts_ms\":" << pts_ms << ",\"detections\":[";
        const char* comma = "";
        for (const auto& detection : input[index].detections) {
            jsonl << comma << '{';
            write_box(jsonl, detection);
            jsonl << '}';
            comma = ",";
        }
        jsonl << "],\"tracks\":[";
        comma = "";
        for (const auto& track : frame.tracks) {
            const bool locked = track.track_id == frame.locked_id;
            csv << frame.frame_idx << ',' << pts_ms << ',' << track.track_id << ',' << track.score << ','
                << track.x1 << ',' << track.y1 << ',' << track.x2 << ',' << track.y2 << ',' << locked << ',' << state << '\n';
            jsonl << comma << "{\"track_id\":" << track.track_id << ",\"locked\":" << locked << ',';
            write_box(jsonl, track);
            jsonl << '}';
            comma = ",";
        }
        jsonl << "],\"locked_id\":";
        if (frame.locked_id) jsonl << frame.locked_id;
        else jsonl << "null";
        jsonl << ",\"selector_state\":\"" << state << "\"}\n";
    }
    csv.close();
    jsonl.close();
}

void write_planning(std::ostream& out, const std::vector<tracking::EvalTracks>& frames) {
    composition::FramingAnchor anchor{{composition::AnchorMode::BboxBaseline}};
    const calibration::CameraModel model{
        {width, height, nominal_focal_px, nominal_focal_px, width / 2.0, height / 2.0, {}, calibration_id}, {1, -1}};
    control::ServoConfig config;
    config.expected_calibration_id = calibration_id;
    config.max_rate_ddeg_s = 60;
    control::VisualServo servo{config};
    const auto reference = composition::preset_reference_px(composition::FramingPreset::CenterEyeLine, width, height);
    std::vector<double> anchor_error_px, yaw_error_deg, pitch_error_deg, planned_yaw_dps, planned_pitch_dps;
    std::size_t active = 0, deadzone = 0, held = 0;
    for (const auto& frame : frames) {
        const auto track = frame.has_authorized_observation
            ? std::find_if(frame.tracks.begin(), frame.tracks.end(), [&](const auto& candidate) {
                  return candidate.track_id == frame.locked_id;
              })
            : frame.tracks.end();
        if (track == frame.tracks.end()) {
            anchor.reset();
            servo.reset();
            continue;
        }
        const auto result = anchor.update({}, {track->x1, track->y1, track->x2, track->y2,
                                               track->score, track->class_id}, frame.pts_ns);
        if (!result.valid) {
            servo.reset();
            ++held;
            continue;
        }
        anchor_error_px.push_back(std::hypot(result.anchor_px.x - reference.x, result.anchor_px.y - reference.y));
        const auto plan = servo.compute(model, {result.anchor_px.x, result.anchor_px.y}, {reference.x, reference.y},
                                        frame.pts_ns, frame.pts_ns, 0.0, result.gain_scale);
        if (plan.status == control::ServoStatus::Active) ++active;
        else if (plan.status == control::ServoStatus::InDeadzone) ++deadzone;
        else {
            ++held;
            continue;
        }
        yaw_error_deg.push_back(std::abs(plan.yaw_err_deg));
        pitch_error_deg.push_back(std::abs(plan.pitch_err_deg));
        planned_yaw_dps.push_back(std::abs(plan.rates.yaw / 10.0));
        planned_pitch_dps.push_back(std::abs(plan.rates.pitch / 10.0));
    }
    out << "{\"anchor_mode\":\"bbox_baseline\",\"reference_px\":[" << reference.x << ',' << reference.y
        << "],\"calibration_id\":\"" << calibration_id << "\",\"nominal\":true,\"active_frames\":" << active
        << ",\"deadzone_frames\":" << deadzone << ",\"held_frames\":" << held << ",\"valid_anchor_frames\":"
        << anchor_error_px.size() << ",\"anchor_error_px\":";
    write_stats(out, anchor_error_px);
    out << ",\"abs_yaw_error_deg\":";
    write_stats(out, yaw_error_deg);
    out << ",\"abs_pitch_error_deg\":";
    write_stats(out, pitch_error_deg);
    out << ",\"abs_planned_yaw_dps\":";
    write_stats(out, planned_yaw_dps);
    out << ",\"abs_planned_pitch_dps\":";
    write_stats(out, planned_pitch_dps);
    out << '}';
}

// Keep half-resolution luma on a temporary file so later events can select frames even from a pipe.
constexpr int preview_width = width / 2;
constexpr int preview_height = height / 2;
using Preview = std::array<std::uint8_t, preview_width * preview_height>;
using Rgb = std::array<std::uint8_t, 3>;

void spool_preview(std::FILE* file, const std::vector<std::uint8_t>& nv12) {
    Preview preview;
    for (int y = 0; y < preview_height; ++y) {
        for (int x = 0; x < preview_width; ++x) preview[y * preview_width + x] = nv12[2 * y * width + 2 * x];
    }
    if (std::fwrite(preview.data(), 1, preview.size(), file) != preview.size()) {
        throw std::runtime_error("cannot spool diagnostic frame");
    }
}

template<class Box>
void overlay(std::vector<Rgb>& image, const Box& box, Rgb color) {
    if (box.x1 >= box.x2 || box.y1 >= box.y2) return;
    const int left = std::clamp(static_cast<int>(box.x1 / 2), 0, preview_width - 1);
    const int top = std::clamp(static_cast<int>(box.y1 / 2), 0, preview_height - 1);
    const int right = std::clamp(static_cast<int>(std::ceil(box.x2 / 2)) - 1, left, preview_width - 1);
    const int bottom = std::clamp(static_cast<int>(std::ceil(box.y2 / 2)) - 1, top, preview_height - 1);
    for (int x = left; x <= right; ++x) {
        image[top * preview_width + x] = color;
        image[bottom * preview_width + x] = color;
    }
    for (int y = top; y <= bottom; ++y) {
        image[y * preview_width + left] = color;
        image[y * preview_width + right] = color;
    }
}

std::set<std::uint64_t> write_keyframes(const fs::path& dir, std::FILE* previews,
                                         const std::vector<tracking::EvalFrame>& input,
                                         const tracking::TrackEvalReport& report) {
    std::set<std::uint64_t> indices;
    if (report.frames.empty()) return indices;
    for (const auto& row : report.safety_replays) {
        if (row.selected_track_id) indices.insert(row.select_frame);
        if (!row.hold_reason.empty()) indices.insert(row.hold_frame);
    }
    for (const auto& event : report.crossing_events) indices.insert(event.peak_frame);
    for (const auto& event : report.occlusion_recoveries) {
        indices.insert(event.lost_frame);
        indices.insert(event.recovered_frame);
    }
    if (indices.empty()) indices.insert(report.frames.front().frame_idx);
    fs::create_directories(dir);
    for (const auto index : indices) {
        Preview preview;
        if (index > static_cast<unsigned long>(std::numeric_limits<long>::max()) / preview.size() ||
            std::fseek(previews, static_cast<long>(index * preview.size()), SEEK_SET) != 0 ||
            std::fread(preview.data(), 1, preview.size(), previews) != preview.size()) {
            throw std::runtime_error("cannot read diagnostic frame");
        }
        std::vector<Rgb> image;
        image.reserve(preview.size());
        for (auto pixel : preview) image.push_back({pixel, pixel, pixel});
        for (const auto& box : input[index].detections) overlay(image, box, {240, 112, 64});
        const auto& frame = report.frames[index];
        for (const auto& track : frame.tracks) {
            overlay(image, track, track.track_id == frame.locked_id ? Rgb{255, 225, 0} : Rgb{64, 255, 128});
        }
        auto out = output_file(dir / ("frame_" + std::to_string(index) + ".ppm"));
        out << "P6\n" << preview_width << ' ' << preview_height << "\n255\n";
        static_assert(sizeof(Rgb) == 3);
        out.write(reinterpret_cast<const char*>(image.data()), static_cast<std::streamsize>(image.size() * sizeof(Rgb)));
        out.close();
    }
    return indices;
}

void write_summary(const Options& opts, const tracking::TrackEvalReport& report, EndToEndTimings& timings,
                   std::size_t trailing_bytes, const std::set<std::uint64_t>& keyframes) {
    auto out = output_file(opts.out / "events.json");
    out << "{\"video\":{\"width\":" << width << ",\"height\":" << height << ",\"format\":\"nv12\",\"fps\":"
        << opts.fps << ",\"frame_bytes\":" << inference::yolo_frame_bytes << ",\"trailing_bytes\":" << trailing_bytes
        << "},\"total_frames\":" << report.total_frames << ",\"total_detections\":" << report.total_detections
        << ",\"person_frames\":" << report.person_frames << ",\"unique_confirmed_ids\":" << report.unique_confirmed_ids
        << ",\"timing_ms\":{\"letterbox_ms\":";
    write_stats(out, timings.letterbox);
    out << ",\"infer_ms\":";
    write_stats(out, timings.infer);
    out << ",\"postprocess_ms\":";
    write_stats(out, timings.postprocess);
    out << ",\"total_ms\":";
    write_stats(out, timings.total);
    out << "},\"occlusion_recoveries\":[";
    const char* comma = "";
    for (const auto& event : report.occlusion_recoveries) {
        out << comma << "{\"track_id\":" << event.track_id << ",\"lost_frame\":" << event.lost_frame
            << ",\"recovered_frame\":" << event.recovered_frame << ",\"gap_frames\":" << event.gap_frames
            << ",\"gap_ms\":" << event.gap_ms << '}';
        comma = ",";
    }
    out << "],\"crossing_events\":[";
    comma = "";
    for (const auto& event : report.crossing_events) {
        out << comma << "{\"track_a\":" << event.track_a << ",\"track_b\":" << event.track_b
            << ",\"start_frame\":" << event.start_frame << ",\"peak_frame\":" << event.peak_frame
            << ",\"end_frame\":" << event.end_frame << ",\"peak_iou\":" << event.peak_iou
            << ",\"crossed_ambiguity_thresh\":" << event.crossed_ambiguity_thresh
            << ",\"a_survived_after\":" << event.a_survived_after << ",\"b_survived_after\":" << event.b_survived_after << '}';
        comma = ",";
    }
    out << "],\"safety_replays\":[";
    comma = "";
    for (const auto& row : report.safety_replays) {
        out << comma << "{\"mode\":\"" << row.mode << "\",\"selected_track_id\":" << row.selected_track_id
            << ",\"select_frame\":" << row.select_frame << ",\"frames_replayed\":" << row.frames_replayed
            << ",\"locked_frames\":" << row.locked_frames << ",\"hold_frame\":" << row.hold_frame
            << ",\"hold_reason\":\"" << row.hold_reason << "\",\"false_authorizations\":" << row.false_authorizations
            << ",\"expired_overrides\":" << row.expired_overrides << ",\"revivals_after_revoke\":" << row.revivals_after_revoke
            << ",\"stall_injected\":" << row.stall_injected
            << ",\"revoke_probes_attempted\":" << row.revoke_probes_attempted
            << ",\"tracker_id_persisted_after_hold\":" << row.tracker_id_persisted_after_hold << '}';
        comma = ",";
    }
    out << "],\"diagnostic_keyframes\":[";
    comma = "";
    for (const auto frame : keyframes) {
        out << comma << frame;
        comma = ",";
    }
    out << "],\"framing_and_servo\":";
    write_planning(out, report.frames);
    out << "}\n";
    out.close();
}

int run(const Options& opts) {
    File input(nullptr, &std::fclose);
    if (opts.stream != "-") {
        input.reset(std::fopen(opts.stream.c_str(), "rb"));
        if (!input) throw std::runtime_error("cannot open NV12 input " + opts.stream);
    }
    auto* source = input ? input.get() : stdin;
    File previews(nullptr, &std::fclose);
    std::vector<std::uint8_t> bytes(inference::yolo_frame_bytes);
    std::vector<tracking::EvalFrame> frames;
    std::size_t trailing_bytes = 0;
    EndToEndTimings timings;
    std::unique_ptr<inference::BpuYoloDetector> detector;
    for (std::uint64_t index = 0; (!opts.max_frames || index < *opts.max_frames) &&
                                 read_frame(source, bytes, trailing_bytes); ++index) {
        if (!detector) {
            detector = std::make_unique<inference::BpuYoloDetector>(opts.model);
            previews.reset(std::tmpfile());
            if (!previews) throw std::runtime_error("cannot create diagnostic frame spool");
        }
        const auto start = Clock::now();
        auto detected = detector->detect(inference::packed_yolo_frame(bytes.data(), bytes.size()));
        timings.total.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
        timings.letterbox.push_back(detected.letterbox_ms);
        timings.infer.push_back(detected.infer_ms);
        timings.postprocess.push_back(detected.postprocess_ms);
        auto& people = detected.detections;
        people.erase(std::remove_if(people.begin(), people.end(), [](const auto& box) { return box.class_id != 0; }),
                     people.end());
        frames.push_back({index, pts_for(index, opts.fps), std::move(people)});
        spool_preview(previews.get(), bytes);
    }
    detector.reset();
    const auto report = tracking::evaluate_track_sequence(frames, {opts.select_frame, width, height});
    fs::create_directories(opts.out);
    write_frames(opts.out, frames, report.frames);
    const auto keyframes = write_keyframes(opts.out / "keyframes", previews.get(), frames, report);
    write_summary(opts, report, timings, trailing_bytes, keyframes);
    std::cout << "frames=" << report.total_frames << " detections=" << report.total_detections
              << " unique_confirmed_ids=" << report.unique_confirmed_ids << " trailing_bytes=" << trailing_bytes
              << " keyframes=" << keyframes.size() << '\n';
    const bool safe = std::all_of(report.safety_replays.begin(), report.safety_replays.end(), [](const auto& row) {
        return row.false_authorizations == 0 && row.expired_overrides == 0 && row.revivals_after_revoke == 0;
    });
    for (const auto& row : report.safety_replays) {
        if (row.mode == "stall300" && !row.stall_injected) {
            std::cerr << "pocket_video_eval: note: stall300 scenario was not exercised (incomplete)\n";
        }
        if (!row.hold_reason.empty() && !row.revoke_probes_attempted) {
            std::cerr << "pocket_video_eval: note: " << row.mode << " revocation probe not attempted (hold at EOF)\n";
        }
    }
    if (!safe) std::cerr << "pocket_video_eval: safety replay failed; see events.json\n";
    return safe ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::cout << usage << '\n';
        return EXIT_SUCCESS;
    }
    try {
        return run(parse_options(argc, argv));
    } catch (const std::invalid_argument& error) {
        std::cerr << "pocket_video_eval: " << error.what() << '\n' << usage << '\n';
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "pocket_video_eval: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
