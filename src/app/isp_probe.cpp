#include "media/x5_camera.hpp"
#include "media/x5_isp_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <csignal>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace {
namespace fs = std::filesystem;
using pocket::media::IspParam;
using pocket::media::X5Camera;
constexpr double tolerance = 1e-6;
constexpr double contrast_step = 0.01;
volatile std::sig_atomic_t interrupted = 0;

void interrupt(int) { interrupted = 1; }

struct Options {
    fs::path out;
    bool test_write_rollback = false;
};

Options parse_options(int argc, char** argv) {
    Options opts;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--out" && opts.out.empty() && i + 1 < argc && argv[i + 1][0] != '-') {
            opts.out = argv[++i];
        } else if (arg == "--test-write-rollback" && !opts.test_write_rollback) {
            opts.test_write_rollback = true;
        } else {
            throw std::invalid_argument("invalid probe arguments");
        }
    }
    if (opts.out.empty()) throw std::invalid_argument("--out is required");
    return opts;
}

class CameraOwner {
public:
    CameraOwner() {
        fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        if (fd_ < 0) throw std::runtime_error("cannot allocate camera ownership socket");
        // Share the camera reservation with Studio.
        constexpr char name[] = "edgevision-pocket-studio-camera";
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        std::memcpy(address.sun_path + 1, name, sizeof(name) - 1);
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&address),
                 offsetof(sockaddr_un, sun_path) + sizeof(name)) != 0) {
            close(fd_);
            throw std::runtime_error("cannot reserve the Studio camera owner");
        }
    }
    ~CameraOwner() { close(fd_); }
    CameraOwner(const CameraOwner&) = delete;
    CameraOwner& operator=(const CameraOwner&) = delete;

private:
    int fd_;
};

int probe(const Options& opts) {
    const CameraOwner owner;
    fs::create_directories(opts.out);
    const auto report_path = opts.out / "isp_probe_report.json";
    const auto report_temp = opts.out / "isp_probe_report.json.tmp";
    if (fs::exists(report_path) || fs::exists(report_temp)) {
        throw std::runtime_error("probe output already exists");
    }
    X5Camera camera((opts.out / "lifecycle.csv").string());
    pocket::media::X5IspBackend backend(camera.isp_vnode_handle());
    pocket::media::IspController controller(backend, {IspParam::Contrast, IspParam::Saturation, IspParam::Sharpness},
                                           tolerance);
    pocket::media::X5IspLiveStats stats;
    const auto& caps = controller.capabilities();
    bool baseline_ready = false, contrast_supported = false, saturation_supported = false;
    bool attempted = false, applied = false, rollback_verified = false;
    double baseline = 0.0, target = 0.0, readback = 0.0, restored_value = 0.0;
    int initial_cproc_mode = -1, active_cproc_mode = -1;
    int frames = 0;
    std::exception_ptr failure;
    try {
        baseline_ready = controller.snapshot_baseline();  // Discovers live capabilities.
        initial_cproc_mode = backend.read_live_stats().cproc_mode;
        contrast_supported = caps.params.at(IspParam::Contrast).supported;
        saturation_supported = caps.params.at(IspParam::Saturation).supported;
        for (; frames < 3 && !interrupted; ++frames) {
            {
                const auto preview = camera.acquire(X5Camera::Stream::preview, 1000);
                if (!preview) throw std::runtime_error("timed out acquiring preview frame");
            }
            const auto frame = camera.acquire(X5Camera::Stream::detection, 1000);
            if (!frame) throw std::runtime_error("timed out acquiring detection frame");
        }
        stats = backend.read_live_stats();
        if (!interrupted && opts.test_write_rollback && contrast_supported) {
            if (!baseline_ready || !backend.read(IspParam::Contrast, baseline)) {
                throw std::runtime_error("contrast baseline unavailable");
            }
            const auto& range = caps.params.at(IspParam::Contrast);
            const auto delta = baseline + contrast_step <= range.max_val ? contrast_step : -contrast_step;
            target = std::clamp(baseline + delta, range.min_val, range.max_val);
            if (!controller.enable_writes(true)) throw std::runtime_error("could not enable ISP writes");
            attempted = true;
            const auto result = controller.apply(IspParam::Contrast, target);
            active_cproc_mode = backend.read_live_stats().cproc_mode;
            applied = result.ok && active_cproc_mode == 1 && std::abs(result.readback - baseline) > tolerance;
            readback = result.readback;
        }
    } catch (...) {
        failure = std::current_exception();
    }
    const bool restored = controller.restore_all_baseline();
    const int restored_cproc_mode = backend.read_live_stats().cproc_mode;
    if (attempted) {
        const bool read_ok = backend.read(IspParam::Contrast, restored_value);
        // When returning to AUTO mode (0), X5 ISP resumes updating contrast immediately;
        // IspController already verified baseline readback while still in MANUAL mode.
        const bool value_ok = read_ok &&
                              (initial_cproc_mode == 1 ? std::abs(restored_value - baseline) <= tolerance : true);
        rollback_verified = restored && !controller.locked_out() && value_ok &&
                            initial_cproc_mode >= 0 && restored_cproc_mode == initial_cproc_mode;
    }
    const auto leases = camera.stats();
    const bool balanced = leases.borrowed == leases.returned && leases.outstanding == 0 &&
                          leases.duplicate_returns == 0;
    const bool run_ok = !interrupted && frames == 3 && !failure && restored && balanced &&
                        (!opts.test_write_rollback || (attempted && applied && rollback_verified));
    const bool close_ok = camera.close(run_ok);

    std::ofstream report;
    report.exceptions(std::ios::failbit | std::ios::badbit);
    report.open(report_temp);
    report << std::boolalpha << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "{\n  \"hist_ok\":" << stats.hist_ok << ",\n  \"hist_bins_sum\":" << stats.hist_bins_sum
           << ",\n  \"exposure_ok\":" << stats.exposure_ok << ",\n  \"awb_ok\":" << stats.awb_ok
           << ",\n  \"cproc_ok\":" << stats.cproc_ok << ",\n  \"cproc_contrast\":" << stats.cproc_contrast
           << ",\n  \"cproc_saturation\":" << stats.cproc_saturation
           << ",\n  \"cproc_mode\":" << stats.cproc_mode
           << ",\n  \"initial_cproc_mode\":" << initial_cproc_mode
           << ",\n  \"active_cproc_mode\":" << active_cproc_mode
           << ",\n  \"restored_cproc_mode\":" << restored_cproc_mode
           << ",\n  \"ae_roi_ok\":" << stats.ae_roi_ok << ",\n  \"ae_zone_ok\":" << stats.ae_zone_ok
           << ",\n  \"nr2d_ok\":" << stats.nr2d_ok << ",\n  \"nr3d_ok\":" << stats.nr3d_ok
           << ",\n  \"wdr_ok\":" << stats.wdr_ok
           << ",\n  \"contrast_supported\":" << contrast_supported
           << ",\n  \"saturation_supported\":" << saturation_supported
           << ",\n  \"sharpness_supported\":false,\n  \"baseline_ready\":" << baseline_ready
           << ",\n  \"detection_frames\":" << frames << ",\n  \"leases_balanced\":" << balanced
           << ",\n  \"write_test_requested\":" << opts.test_write_rollback
           << ",\n  \"write_test_attempted\":" << attempted << ",\n  \"apply_ok\":" << applied
           << ",\n  \"baseline\":" << baseline << ",\n  \"target\":" << target << ",\n  \"readback\":" << readback
           << ",\n  \"restored_value\":" << restored_value << ",\n  \"rollback_verified\":" << rollback_verified
           << ",\n  \"locked_out\":" << controller.locked_out() << ",\n  \"close_ok\":" << close_ok
           << ",\n  \"passed\":" << (run_ok && close_ok) << "\n}\n";
    report.close();
    fs::rename(report_temp, report_path);
    if (failure) std::rethrow_exception(failure);
    return run_ok && close_ok ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    try {
        return probe(parse_options(argc, argv));
    } catch (const std::invalid_argument& error) {
        std::cerr << "pocket_isp_probe: " << error.what()
                  << "\nUsage: pocket_isp_probe --out DIR [--test-write-rollback]\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "pocket_isp_probe: " << error.what() << '\n';
        return 1;
    }
}
