#include "record/vpu_recorder.hpp"

#include "quality/color_pipeline.hpp"

#ifndef POCKET_TEST_VPU_ENCODER
#include <hb_media_codec.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace pocket::record {
namespace {
using Clock = std::chrono::steady_clock;
using File = std::unique_ptr<std::FILE, decltype(&std::fclose)>;
constexpr std::size_t luma_bytes = record_width * record_height;

#if defined(POCKET_HAS_X5_SDK)
constexpr std::size_t packet_capacity = (record_bytes + 1023) & ~std::size_t{1023};

struct Packet {
    std::vector<std::uint8_t> data = std::vector<std::uint8_t>(packet_capacity);
    std::size_t bytes = 0;
    std::uint32_t frame_id = 0;
    std::uint64_t capture_ns = 0, pts_us = 0;
};

class PacketQueue {
public:
    Packet* reserve() {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return depth_ < packets_.size() || finished_; });
        return finished_ ? nullptr : &packets_[(head_ + depth_) % packets_.size()];
    }

    void commit() {
        std::lock_guard<std::mutex> lock(mutex_);
        ++depth_;
        ready_.notify_all();
    }

    const Packet* front() {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return depth_ || finished_; });
        return depth_ ? &packets_[head_] : nullptr;
    }

    void release() {
        std::lock_guard<std::mutex> lock(mutex_);
        head_ = (head_ + 1) % packets_.size();
        --depth_;
        ready_.notify_all();
    }

    void finish() {
        std::lock_guard<std::mutex> lock(mutex_);
        finished_ = true;
        ready_.notify_all();
    }

private:
    std::array<Packet, 4> packets_{};
    std::mutex mutex_;
    std::condition_variable ready_;
    std::size_t head_ = 0, depth_ = 0;
    bool finished_ = false;
};
#endif

#ifndef POCKET_TEST_VPU_ENCODER
constexpr int codec_timeout_ms = 1000;

void check_codec(const char* stage, int rc) {
    if (rc) throw std::runtime_error(std::string(stage) + " rc=" + std::to_string(rc));
}

class Encoder {
public:
    ~Encoder() {
        const int rc = close();
        if (rc) std::fprintf(stderr, "VPU shutdown rc=%d\n", rc);
    }

    void open(quality::ColorMatrix output_matrix) {
        output_matrix_ = output_matrix == quality::ColorMatrix::Bt709
            ? quality::ColorMatrix::Bt709 : quality::ColorMatrix::Bt601;
        context_.encoder = 1;
        context_.codec_id = MEDIA_CODEC_ID_H264;
        auto& p = context_.video_enc_params;
        p.width = record_width;
        p.height = record_height;
        p.pix_fmt = MC_PIXEL_FORMAT_NV12;
        p.bitstream_buf_size = packet_capacity;
        p.frame_buf_count = 5;
        p.bitstream_buf_count = 8;
        p.gop_params.gop_preset_idx = 1;  // X5 supports this low-delay IP GOP.
        p.gop_params.decoding_refresh_type = 2;
        p.enable_user_pts = 1;
        p.rot_degree = MC_CCW_0;
        p.mir_direction = MC_DIRECTION_NONE;
        p.rc_params.mode = MC_AV_RC_MODE_H264CBR;
        check_codec("VPU rate control defaults", hb_mm_mc_get_rate_control_config(&context_, &p.rc_params));
        p.rc_params.h264_cbr_params.frame_rate = record_fps;
        p.rc_params.h264_cbr_params.intra_period = record_fps;
        p.rc_params.h264_cbr_params.bit_rate = 5000;
        check_codec("VPU initialize", hb_mm_mc_initialize(&context_));
        initialized_ = true;
        configure_vui();
        check_codec("VPU configure", hb_mm_mc_configure(&context_));
        mc_av_codec_startup_params_t startup{};
        check_codec("VPU start", hb_mm_mc_start(&context_, &startup));
        started_ = true;
    }

    std::size_t encode(const Frame& frame, std::uint64_t pts_us, Packet& packet,
                      std::mutex& config_mutex, const quality::ColorConfig& config) {
        quality::ColorConfig snapshot;
        {
            std::lock_guard<std::mutex> lock(config_mutex);
            snapshot = config;
        }
        // SPS color information is fixed for this recording. Grade the copy into
        // that color space while allowing software profiles to change live.
        snapshot.output = {output_matrix_, quality::ColorRange::Limited};
        if (snapshot.input.matrix == quality::ColorMatrix::Unknown) {
            snapshot.input.matrix = quality::ColorMatrix::Bt601;
        }
        if (snapshot.input.range == quality::ColorRange::Unknown) {
            snapshot.input.range = quality::ColorRange::Limited;
        }
        if (!(snapshot == color_config_)) {
            color_pipeline_ = quality::ColorPipeline(snapshot);
            color_config_ = snapshot;
        }
        media_codec_buffer_t input{};
        check_codec("VPU dequeue input", hb_mm_mc_dequeue_input_buffer(&context_, &input, codec_timeout_ms));
        if (!input.vframe_buf.vir_ptr[0] || !input.vframe_buf.vir_ptr[1]) {
            throw std::runtime_error("VPU input is missing an NV12 plane");
        }
        color_pipeline_.grade_nv12_planes(frame.nv12.data(), frame.nv12.data() + luma_bytes,
                                          record_width, record_height, record_width,
                                          reinterpret_cast<std::uint8_t*>(input.vframe_buf.vir_ptr[0]),
                                          reinterpret_cast<std::uint8_t*>(input.vframe_buf.vir_ptr[1]),
                                          record_width);
        input.vframe_buf.pts = pts_us;
        check_codec("VPU queue input", hb_mm_mc_queue_input_buffer(&context_, &input, codec_timeout_ms));

        media_codec_buffer_t output{};
        media_codec_output_buffer_info_t info{};
        check_codec("VPU dequeue output", hb_mm_mc_dequeue_output_buffer(&context_, &output, &info,
                                                                        codec_timeout_ms));
        const auto& stream = output.vstream_buf;
        const auto size = stream.size;
        const bool valid = stream.vir_ptr && size > 0 &&
            static_cast<std::size_t>(size) <= packet.data.size() && stream.pts == pts_us;
        if (valid) std::memcpy(packet.data.data(), stream.vir_ptr, size);
        const auto actual_pts = stream.pts;
        check_codec("VPU return output", hb_mm_mc_queue_output_buffer(&context_, &output, codec_timeout_ms));
        if (!valid) {
            throw std::runtime_error("VPU output size=" + std::to_string(size) +
                                     " pts=" + std::to_string(actual_pts) +
                                     " expected pts=" + std::to_string(pts_us));
        }
        return size;
    }

    int close() {
        const int stop_rc = std::exchange(started_, false) ? hb_mm_mc_stop(&context_) : 0;
        const int release_rc = std::exchange(initialized_, false) ? hb_mm_mc_release(&context_) : 0;
        return stop_rc ? stop_rc : release_rc;
    }

private:
    void configure_vui() {
        mc_video_vui_params_t vui{};
        const int get_rc = hb_mm_mc_get_vui_config(&context_, &vui);
        auto& h264 = vui.h264_vui;
        if (get_rc != 0) {
            vui = {};
            std::fprintf(stderr, "VPU VUI get_vui_config rc=%d\n", get_rc);
            h264.aspect_ratio_idc = 1;
            h264.vui_fixed_frame_rate_flag = 1;
        }
        if (h264.sar_width == 0) h264.sar_width = 1;
        if (h264.sar_height == 0) h264.sar_height = 1;
        if (h264.vui_num_units_in_tick == 0) h264.vui_num_units_in_tick = 1000;
        if (h264.vui_time_scale == 0) h264.vui_time_scale = static_cast<hb_u32>(record_fps * 1000);
        const hb_u8 color_code = output_matrix_ == quality::ColorMatrix::Bt709 ? 1 : 6;
        h264.video_signal_type_present_flag = 1;
        h264.video_format = 5;
        h264.video_full_range_flag = 0;
        h264.colour_description_present_flag = 1;
        h264.colour_primaries = color_code;
        h264.transfer_characteristics = color_code;
        h264.matrix_coefficients = color_code;
        const int set_rc = hb_mm_mc_set_vui_config(&context_, &vui);
        if (set_rc == 0) {
            std::fprintf(stderr, "VPU VUI configured color_code=%u full_range=0 get_rc=%d\n",
                         static_cast<unsigned>(color_code), get_rc);
        } else {
            std::fprintf(stderr, "VPU VUI config skipped get_rc=%d set_rc=%d\n", get_rc, set_rc);
        }
    }

    quality::ColorConfig color_config_{};
    quality::ColorMatrix output_matrix_{quality::ColorMatrix::Bt601};
    quality::ColorPipeline color_pipeline_{};
    media_codec_context_t context_{};
    bool initialized_ = false;
    bool started_ = false;
};
#else
// The recorder test exercises the real queue, worker and filesystem with no SDK.
class Encoder {
public:
    void open(quality::ColorMatrix) {}
    std::size_t write(const Frame&, std::uint64_t, std::FILE* video,
                      std::mutex&, const quality::ColorConfig&) {
        if (std::fputc(0, video) == EOF) throw std::runtime_error("write test packet failed");
        return 1;
    }
    int close() { return 0; }
};

void check_codec(const char*, int) {}
#endif

void close_output(File& file) {
    const bool synced = std::fflush(file.get()) == 0 && fsync(fileno(file.get())) == 0;
    const bool closed = std::fclose(file.release()) == 0;
    if (!synced || !closed) throw std::runtime_error("flush/fsync recording output failed");
}

bool write_ppm(std::FILE* file, const Frame& frame) {
    if (std::fprintf(file, "P6\n%d %d\n255\n", record_width, record_height) < 0) return false;
    std::array<std::uint8_t, record_width * 3> row{};
    const auto clamp = [](int value) { return std::clamp(value / 256, 0, 255); };
    for (int y = 0; y < record_height; ++y) {
        const auto* luma = frame.nv12.data() + y * record_width;
        const auto* chroma = frame.nv12.data() + luma_bytes + (y / 2) * record_width;
        for (int x = 0; x < record_width; ++x) {
            const int level = 298 * (luma[x] - 16) + 128;
            const int u = chroma[x & ~1] - 128;
            const int v = chroma[x | 1] - 128;
            row[3 * x] = clamp(level + 409 * v);
            row[3 * x + 1] = clamp(level - 100 * u - 208 * v);
            row[3 * x + 2] = clamp(level + 516 * u);
        }
        if (std::fwrite(row.data(), 1, row.size(), file) != row.size()) return false;
    }
    return true;
}
}

struct VpuRecorder::Session {
    Session(const std::filesystem::path& output, VpuOptions settings, VpuRecorder& recorder)
        : stem(output), options(settings), queue(settings.queue_capacity), owner(recorder) {}

    VpuStatusSnapshot status() const {
        std::lock_guard<std::mutex> lock(status_mutex);
        const auto counters = queue.live_stats();
        return {state, encoded, counters.dropped, encoded_pts_us, counters.depth, status_error,
                queue.oldest_pts_ns()};
    }

    void fail(const char* error) {
        accepting.store(false);
        std::lock_guard<std::mutex> lock(status_mutex);
        status_error = error;
        state = VpuState::Failed;
    }

    void finish() {
        accepting.store(false);
        {
            std::lock_guard<std::mutex> lock(status_mutex);
            if (state == VpuState::Starting || state == VpuState::Recording) state = VpuState::Draining;
        }
        queue.finish();
    }

    bool space_available() {
        const auto dir = stem.has_parent_path() ? stem.parent_path() : std::filesystem::path(".");
        const auto available = std::filesystem::space(dir).available;
        if (queue.check_space(available, options.min_free_mib)) return true;
        stats.low_space_available_mib = available / (1024 * 1024);
        stats.low_space_elapsed_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now() - started).count();
        std::fprintf(stderr, "VPU low_space free_mib=%" PRIu64 " min_free_mib=%" PRIu64 "\n",
                     stats.low_space_available_mib, options.min_free_mib);
        stats.error = "insufficient recording disk space";
        fail("insufficient recording disk space");
        return false;
    }

    void write_pts(std::FILE* file, std::uint32_t frame_id, std::uint64_t capture_ns,
                   std::uint64_t pts_us, std::size_t bytes) {
        if (std::fprintf(file, "%" PRIu32 ",%" PRIu64 ",%" PRIu64 ",%zu\n",
                         frame_id, capture_ns, pts_us, bytes) < 0) {
            throw std::runtime_error("write VPU PTS audit failed");
        }
        ++stats.encoded;
        stats.bytes += bytes;
        std::lock_guard<std::mutex> lock(status_mutex);
        encoded_pts_us = pts_us;
        encoded = stats.encoded;
    }

    bool ready_to_write() {
        if (options.slow_disk_ms) {
            std::this_thread::sleep_for(std::chrono::milliseconds(options.slow_disk_ms));
        }
        return stats.encoded == 0 || stats.encoded % 30 != 0 || space_available();
    }

#if defined(POCKET_HAS_X5_SDK)
    void write_async(Encoder& encoder, std::FILE* video, std::FILE* pts) {
        PacketQueue packets;
        std::exception_ptr writer_error;
        std::thread writer([&] {
            try {
                while (const auto* packet = packets.front()) {
                    if (!ready_to_write()) break;
                    if (std::fwrite(packet->data.data(), 1, packet->bytes, video) != packet->bytes)
                        throw std::runtime_error("write H.264 failed");
                    write_pts(pts, packet->frame_id, packet->capture_ns, packet->pts_us, packet->bytes);
                    packets.release();
                }
            } catch (...) {
                writer_error = std::current_exception();
                accepting.store(false);
                queue.abort();
            }
            packets.finish();
        });
        try {
            std::uint64_t first_ns = 0, last_pts_us = 0;
            bool has_pts = false;
            while (const auto frame = queue.take()) {
                auto* packet = packets.reserve();
                if (!packet) break;
                if (frame->nv12.size() != record_bytes) throw std::runtime_error("invalid 1080p NV12 size");
                if (!has_pts) first_ns = frame->pts_ns;
                const auto pts_us = (frame->pts_ns - first_ns) / 1000;
                if (has_pts && pts_us <= last_pts_us) throw std::runtime_error("VPU PTS regressed");
                packet->bytes = encoder.encode(*frame, pts_us, *packet, owner.color_mutex_, owner.color_config_);
                packet->frame_id = frame->id;
                packet->capture_ns = frame->pts_ns;
                packet->pts_us = pts_us;
                last_pts_us = pts_us;
                has_pts = true;
                packets.commit();
            }
        } catch (...) {
            packets.finish();
            writer.join();
            throw;
        }
        packets.finish();
        writer.join();
        if (writer_error) std::rethrow_exception(writer_error);
    }
#endif

    void run() {
        const std::filesystem::path video_final(stem.string() + ".h264");
        const std::filesystem::path pts_final(stem.string() + ".pts.csv");
        const std::filesystem::path video_part(stem.string() + ".h264.part");
        const std::filesystem::path pts_part(stem.string() + ".pts.csv.part");
        bool pts_published = false;
        try {
            if (!space_available()) return;
            File video(std::fopen(video_part.c_str(), "wbx"), &std::fclose);
            File pts(std::fopen(pts_part.c_str(), "wx"), &std::fclose);
            if (!video || !pts ||
                std::fputs("frame_id,capture_mono_ns,vpu_pts_us,packet_bytes\n", pts.get()) < 0) {
                throw std::runtime_error("cannot create recording output");
            }
            Encoder encoder;
            quality::ColorMatrix output_matrix;
            {
                std::lock_guard<std::mutex> lock(owner.color_mutex_);
                output_matrix = owner.color_config_.output.matrix;
            }
            encoder.open(output_matrix);
            {
                std::lock_guard<std::mutex> lock(status_mutex);
                if (state == VpuState::Starting) state = VpuState::Recording;
            }
#if defined(POCKET_HAS_X5_SDK)
            write_async(encoder, video.get(), pts.get());
#else
            std::uint64_t first_ns = 0;
            std::uint64_t last_pts_us = 0;
            while (const auto frame = queue.take()) {
                if (!ready_to_write()) break;
                if (frame->nv12.size() != record_bytes) throw std::runtime_error("invalid 1080p NV12 size");
                if (!stats.encoded) first_ns = frame->pts_ns;
                const auto pts_us = (frame->pts_ns - first_ns) / 1000;
                if (stats.encoded && pts_us <= last_pts_us) throw std::runtime_error("VPU PTS regressed");
                const auto bytes = encoder.write(*frame, pts_us, video.get(), owner.color_mutex_,
                                                 owner.color_config_);
                write_pts(pts.get(), frame->id, frame->pts_ns, pts_us, bytes);
                last_pts_us = pts_us;
            }
#endif
            check_codec("VPU shutdown", encoder.close());
            close_output(video);
            close_output(pts);
            std::filesystem::rename(pts_part, pts_final);
            pts_published = true;
            std::filesystem::rename(video_part, video_final);
            {
                std::lock_guard<std::mutex> lock(status_mutex);
                if (state != VpuState::Failed) state = VpuState::Stopped;
            }
        } catch (const std::exception& error) {
            queue.abort();
            fail(error.what());
            std::error_code ec;
            std::filesystem::remove(video_part, ec);
            std::filesystem::remove(pts_part, ec);
            if (pts_published) std::filesystem::remove(pts_final, ec);
            stats.error = error.what();
            std::fprintf(stderr, "%s\n", error.what());
        }
    }

    const std::filesystem::path stem;
    const VpuOptions options;
    const Clock::time_point started = Clock::now();
    BoundedRecordQueue queue;
    VpuRecorder& owner;
    std::atomic<bool> accepting{true};
    mutable std::mutex status_mutex;
    VpuState state = VpuState::Starting;
    std::uint64_t encoded = 0;
    std::uint64_t encoded_pts_us = 0;
    std::string status_error;
    VpuStats stats;
    std::thread worker;
};

VpuRecorder::VpuRecorder() = default;

VpuRecorder::~VpuRecorder() { stop(); }

void VpuRecorder::start(const std::filesystem::path& stem, VpuOptions options) {
    const auto previous = std::atomic_load(&session_);
    if (previous && previous->worker.joinable()) throw std::logic_error("recording is already active");
    auto session = std::make_shared<Session>(stem, options, *this);
    session->worker = std::thread([session] { session->run(); });
    std::atomic_store(&session_, std::move(session));
}

void VpuRecorder::set_color_config(quality::ColorConfig config) {
    std::lock_guard<std::mutex> lock(color_mutex_);
    color_config_ = config;
}

bool VpuRecorder::offer(const FramePtr& frame) {
    const auto session = std::atomic_load(&session_);
    return session && session->accepting.load() && session->queue.offer(frame);
}

VpuStats VpuRecorder::stop() {
    const auto session = std::atomic_load(&session_);
    if (!session || !session->worker.joinable()) return {};
    session->finish();
    session->worker.join();
    session->stats.queue = session->queue.stats();
    return std::move(session->stats);
}

VpuStatusSnapshot VpuRecorder::status() const {
    const auto session = std::atomic_load(&session_);
    return session ? session->status() : VpuStatusSnapshot{};
}

bool write_snapshot(const std::filesystem::path& destination, const Frame& frame) {
    if (frame.nv12.size() != record_bytes) return false;
    auto tmp = destination.string() + ".tmp.XXXXXX";
    const auto parent = destination.has_parent_path() ? destination.parent_path() : std::filesystem::path(".");
    const int directory = open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (directory < 0) return false;
    const int fd = mkstemp(tmp.data());
    auto* file = fd < 0 ? nullptr : fdopen(fd, "wb");
    bool synced = false;
    if (file) {
        synced = write_ppm(file, frame) && std::fflush(file) == 0 && fsync(fd) == 0;
        synced = (std::fclose(file) == 0) && synced;
    } else if (fd >= 0) {
        close(fd);
    }
    const bool renamed = synced && renameat2(AT_FDCWD, tmp.c_str(), AT_FDCWD, destination.c_str(),
                                             RENAME_NOREPLACE) == 0;
    const bool committed = renamed && fsync(directory) == 0;
    if (renamed && !committed) unlink(destination.c_str());
    if (fd >= 0 && !renamed) unlink(tmp.c_str());
    close(directory);
    return committed;
}

}  // namespace pocket::record
