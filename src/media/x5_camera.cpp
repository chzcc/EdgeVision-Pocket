#include "media/x5_camera.hpp"

#include <hb_camera_interface.h>
#include <hb_mem_mgr.h>
#include <hbn_api.h>
extern "C" {
#include <vp_sensors.h>
}
#include <vse_cfg.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <utility>

namespace pocket::media {
namespace {
constexpr int sensor_index = 11;
constexpr int buffers_per_output = 3;

std::uint64_t monotonic_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

constexpr std::int64_t buffer_flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                                     HB_MEM_USAGE_CPU_WRITE_OFTEN | HB_MEM_USAGE_CACHED;

hbn_buf_alloc_attr_t allocation() {
    hbn_buf_alloc_attr_t value{};
    value.flags = buffer_flags;
    value.buffers_num = buffers_per_output;
    value.is_contig = 1;
    return value;
}
}  // namespace

struct X5Camera::Impl {
    std::unique_ptr<std::FILE, decltype(&std::fclose)> log;
    const PreviewSize preview;
    X5FrameStats counts{};
    camera_handle_t camera{};
    hbn_vnode_handle_t vin{}, isp{}, vse{};
    hbn_vflow_handle_t flow{};
    bool memory_open = false, camera_open = false;
    bool vin_open = false, isp_open = false, vse_open = false, flow_open = false;
    bool vin_bound = false, isp_bound = false, attached = false, started = false;
    bool log_ok = true, closed = false, close_ok = false, return_failed = false;
    struct DeferredEvent {
        std::uint64_t mono_ns = 0;
        const char* stage = nullptr;
        int rc = 0;
    };
    std::array<DeferredEvent, 64> deferred_get_errors{};
    std::size_t deferred_count = 0;
    std::size_t deferred_dropped = 0;

    Impl(const std::string& path, PreviewSize size)
        : log(std::fopen(path.c_str(), "wx"), &std::fclose), preview(size) {
        if (!log) throw std::runtime_error("cannot create lifecycle.csv");
        if (std::fputs("mono_ns,stage,rc\n", log.get()) < 0) {
            throw std::runtime_error("cannot write lifecycle.csv");
        }
    }

    ~Impl() { close(false); }

    void record(const char* stage, const char* code) noexcept {
        const bool wrote = std::fprintf(log.get(), "%" PRIu64 ",%s,%s\n",
                                        monotonic_ns(), stage, code) >= 0;
        log_ok &= wrote && std::fflush(log.get()) == 0;
    }

    bool record(const char* stage, int code) noexcept {
        char value[24]{};
        std::snprintf(value, sizeof(value), "%d", code);
        record(stage, value);
        if (code) std::fprintf(stderr, "X5 %s rc=%d\n", stage, code);
        return !code && log_ok;
    }

    void check(const char* stage, int code) {
        if (!record(stage, code)) throw std::runtime_error(std::string(stage) + " failed");
    }

    void check_open(const char* stage, int code, bool& open) {
        open = code == 0;
        check(stage, code);
    }

    void open() {
        check("sensor_index", vp_get_sensors_list_number() > sensor_index ? 0 : -1);
        auto* sensor = vp_sensor_config_list[sensor_index];
        check("sensor_identity", sensor && sensor->sensor_type == SENSOR_TYPE_NORMAL &&
              std::strcmp(sensor->sensor_name, "imx415-30fps-4lane") == 0 ? 0 : -1);
        vp_csi_config_t csi{};
        check("sensor_probe", vp_sensor_fixed_mipi_host(sensor, &csi));
        check("csi0", csi.index == 0 ? 0 : -1);
        check_open("memory_open", hb_mem_module_open(), memory_open);
        check_open("camera_open", hbn_camera_create(sensor->camera_config, &camera), camera_open);

        // Offline (DDR) VIN-to-ISP and ISP-to-VSE, as in the A1 recovery path.
        auto vin_attr = *sensor->vin_node_attr;
        auto vin_output = *sensor->vin_ochn_attr;
        vin_attr.cim_attr.cim_isp_flyby = 0;
        vin_output.ddr_en = 1;
        auto pool = allocation();
        check_open("vin_open", hbn_vnode_open(HB_VIN, vin_attr.cim_attr.mipi_rx, AUTO_ALLOC_ID, &vin),
                   vin_open);
        check("vin_attr", hbn_vnode_set_attr(vin, &vin_attr));
        check("vin_input", hbn_vnode_set_ichn_attr(vin, 0, sensor->vin_ichn_attr));
        check("vin_output", hbn_vnode_set_ochn_attr(vin, 0, &vin_output));
        if (!csi.mclk_is_not_configed) {
            auto extra = *sensor->vin_attr_ex;
            for (unsigned index = 0; index < VIN_ATTR_EX_INVALID; ++index) {
                if ((extra.vin_attr_ex_mask & (std::uint64_t{1} << index)) == 0) continue;
                extra.ex_attr_type = static_cast<vin_attr_ex_type_e>(index);
                check("vin_extra", hbn_vnode_set_attr_ex(vin, &extra));
            }
        }
        check("vin_pool", hbn_vnode_set_ochn_buf_attr(vin, 0, &pool));

        auto isp_attr = *sensor->isp_attr;
        auto isp_output = *sensor->isp_ochn_attr;
        isp_attr.input_mode = DDR_MODE;
        isp_output.ddr_en = CAM_TRUE;
        check_open("isp_open", hbn_vnode_open(HB_ISP, 0, AUTO_ALLOC_ID, &isp), isp_open);
        check("isp_attr", hbn_vnode_set_attr(isp, &isp_attr));
        check("isp_output", hbn_vnode_set_ochn_attr(isp, 0, &isp_output));
        check("isp_input", hbn_vnode_set_ichn_attr(isp, 0, sensor->isp_ichn_attr));
        check("isp_pool", hbn_vnode_set_ochn_buf_attr(isp, 0, &pool));
        isp_ichn_attr_t isp_input{};
        check("isp_input_attr", hbn_vnode_get_ichn_attr(isp, 0, &isp_input));
        check("isp_input_size", isp_input.width == 3840 && isp_input.height == 2160 ? 0 : -1);

        check_open("vse_open", hbn_vnode_open(HB_VSE, 0, AUTO_ALLOC_ID, &vse), vse_open);
        vse_attr_t vse_attr{};
        vse_ichn_attr_t input{};
        input.width = isp_input.width;
        input.height = isp_input.height;
        input.fmt = FRM_FMT_NV12;
        input.bit_width = 8;
        check("vse_attr", hbn_vnode_set_attr(vse, &vse_attr));
        check("vse_input", hbn_vnode_set_ichn_attr(vse, 0, &input));
        for (unsigned channel = 0; channel < 2; ++channel) {
            vse_ochn_attr_t output{};
            output.chn_en = CAM_TRUE;
            output.roi.w = input.width;
            output.roi.h = input.height;
            output.fmt = FRM_FMT_NV12;
            output.bit_width = 8;
            output.target_w = channel == 0 ? inference::yolo_width : preview.width;
            output.target_h = channel == 0 ? inference::yolo_height : preview.height;
            check(channel == 0 ? "vse_output_0" : "vse_output_1",
                  hbn_vnode_set_ochn_attr(vse, channel, &output));
            check(channel == 0 ? "vse_pool_0" : "vse_pool_1",
                  hbn_vnode_set_ochn_buf_attr(vse, channel, &pool));
        }

        check_open("flow_open", hbn_vflow_create(&flow), flow_open);
        check("flow_add_vin", hbn_vflow_add_vnode(flow, vin));
        check("flow_add_isp", hbn_vflow_add_vnode(flow, isp));
        check("flow_add_vse", hbn_vflow_add_vnode(flow, vse));
        check_open("vin_to_isp", hbn_vflow_bind_vnode(flow, vin, 0, isp, 0), vin_bound);
        check_open("isp_to_vse", hbn_vflow_bind_vnode(flow, isp, 0, vse, 0), isp_bound);
        check_open("attach_camera", hbn_camera_attach_to_vin(camera, vin), attached);
        check_open("flow_start", hbn_vflow_start(flow), started);
    }

    bool close(bool run_ok) noexcept {
        if (closed) return close_ok;
        closed = true;
        const bool balanced = counts.borrowed == counts.returned && counts.outstanding == 0 &&
                              counts.duplicate_returns == 0;
        bool ok = run_ok && balanced;
        for (std::size_t i = 0; i < deferred_count; ++i) {
            const auto& ev = deferred_get_errors[i];
            const bool wrote = std::fprintf(log.get(), "%" PRIu64 ",%s,%d\n",
                                            ev.mono_ns, ev.stage, ev.rc) >= 0;
            log_ok &= wrote && std::fflush(log.get()) == 0;
            std::fprintf(stderr, "X5 %s rc=%d\n", ev.stage, ev.rc);
        }
        if (deferred_dropped > 0) {
            char count_buf[32]{};
            std::snprintf(count_buf, sizeof(count_buf), "%zu", deferred_dropped);
            record("get_errors_dropped", count_buf);
        }
        if (started) {
            const int rc = hbn_vflow_pause(flow);
            ok &= record("flow_pause", rc);
            if (!rc) std::this_thread::sleep_for(std::chrono::milliseconds(160));
            ok &= record("flow_stop_begin", 0);
            ok &= record("flow_stop", hbn_vflow_stop(flow));
        }
        if (isp_bound) ok &= record("unbind_isp_vse", hbn_vflow_unbind_vnode(flow, isp, 0, vse, 0));
        if (vin_bound) ok &= record("unbind_vin_isp", hbn_vflow_unbind_vnode(flow, vin, 0, isp, 0));
        if (attached) ok &= record("detach_camera", hbn_camera_detach_from_vin(camera));
        if (vse_open) {
            hbn_vnode_close(vse);
            record("vse_close", "void");
        }
        if (isp_open) {
            hbn_vnode_close(isp);
            record("isp_close", "void");
        }
        if (vin_open) {
            hbn_vnode_close(vin);
            record("vin_close", "void");
        }
        if (camera_open) ok &= record("camera_close", hbn_camera_destroy(camera));
        if (flow_open) {
            hbn_vflow_destroy(flow);
            record("flow_close", "void");
        }
        if (memory_open) ok &= record("memory_close", hb_mem_module_close());
        if (started) record("external_reopen_wait_1000ms", 0);
        record("exit_rc", ok && log_ok ? 0 : 1);
        close_ok = ok && log_ok;
        log.reset();
        return close_ok;
    }
};

struct X5Camera::FrameLease::State {
    std::shared_ptr<Impl> camera;
    hbn_vnode_image_t image{};
    unsigned channel = 0;
    std::uint64_t received = 0;

    ~State() {
        if (!camera) return;
        const int rc = hbn_vnode_releaseframe(camera->vse, channel, &image);
        if (rc) {
            camera->return_failed = true;
            camera->record("release_frame", rc);
        } else {
            ++camera->counts.returned;
            --camera->counts.outstanding;
        }
    }
};

X5Camera::FrameLease::FrameLease() = default;
X5Camera::FrameLease::FrameLease(std::unique_ptr<State> state) : state_(std::move(state)) {}
X5Camera::FrameLease::~FrameLease() = default;
X5Camera::FrameLease::FrameLease(FrameLease&&) noexcept = default;
X5Camera::FrameLease& X5Camera::FrameLease::operator=(FrameLease&&) noexcept = default;
X5Camera::FrameLease::operator bool() const { return static_cast<bool>(state_); }
std::uint32_t X5Camera::FrameLease::frame_id() const {
    if (!state_) throw std::runtime_error("empty camera lease");
    return state_->image.info.frame_id;
}
std::uint64_t X5Camera::FrameLease::source_timestamp() const {
    if (!state_) throw std::runtime_error("empty camera lease");
    return state_->image.info.timestamps;
}
std::uint64_t X5Camera::FrameLease::received_ns() const {
    if (!state_) throw std::runtime_error("empty camera lease");
    return state_->received;
}

inference::Nv12View X5Camera::FrameLease::nv12() const {
    if (!state_) throw std::runtime_error("empty camera lease");
    const auto& buffer = state_->image.buffer;
    const int width = state_->channel == 0 ? inference::yolo_width : state_->camera->preview.width;
    const int height = state_->channel == 0 ? inference::yolo_height : state_->camera->preview.height;
    if (buffer.format != MEM_PIX_FMT_NV12 || buffer.plane_cnt != 2 || buffer.width != width ||
        buffer.height != height || buffer.stride < width) {
        throw std::runtime_error("unexpected VSE NV12 layout");
    }
    const auto stride = static_cast<std::size_t>(buffer.stride);
    for (int plane = 0; plane < 2; ++plane) {
        if (!buffer.virt_addr[plane] || buffer.size[plane] < stride * ((height >> plane) - 1) + width) {
            throw std::runtime_error("short VSE plane");
        }
        const int rc = hb_mem_invalidate_buf_with_vaddr(
            reinterpret_cast<std::uintptr_t>(buffer.virt_addr[plane]), buffer.size[plane]);
        if (rc) state_->camera->check("VSE cache invalidate", rc);
    }
    return {{buffer.virt_addr[0], buffer.size[0], stride}, {buffer.virt_addr[1], buffer.size[1], stride}};
}

X5Camera::X5Camera(const std::string& lifecycle_path, PreviewSize preview) {
    if (preview.width <= 0 || preview.height <= 0 || preview.width % 2 || preview.height % 2) {
        throw std::invalid_argument("preview size must be positive and even for NV12");
    }
    impl_ = std::make_shared<Impl>(lifecycle_path, preview);
    impl_->open();
}

X5Camera::~X5Camera() = default;

X5Camera::FrameLease X5Camera::acquire(Stream stream, unsigned timeout_ms) {
    if (impl_->closed || impl_->return_failed) {
        throw std::runtime_error("camera unavailable");
    }
    auto state = std::make_unique<FrameLease::State>();
    state->channel = stream == Stream::detection ? 0 : 1;
    const int rc = hbn_vnode_getframe(impl_->vse, state->channel, timeout_ms, &state->image);
    state->received = monotonic_ns();
    if (rc) {
        ++impl_->counts.get_errors;
        if (impl_->deferred_count < impl_->deferred_get_errors.size()) {
            impl_->deferred_get_errors[impl_->deferred_count++] = {
                state->received, state->channel == 0 ? "get_detection" : "get_preview", rc};
        } else {
            ++impl_->deferred_dropped;
        }
        return {};
    }
    ++impl_->counts.borrowed;
    ++impl_->counts.outstanding;
    impl_->counts.max_held = std::max(impl_->counts.max_held, impl_->counts.outstanding);
    state->camera = impl_;
    return FrameLease(std::move(state));
}

X5FrameStats X5Camera::stats() const { return impl_->counts; }

std::int64_t X5Camera::isp_vnode_handle() const {
    return impl_->isp_open && !impl_->closed ? static_cast<std::int64_t>(impl_->isp) : 0;
}

bool X5Camera::close(bool run_ok) {
    if (impl_.use_count() != 1) return false;
    return impl_->close(run_ok);
}

}  // namespace pocket::media
