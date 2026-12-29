#pragma once

#include "media/isp_controller.hpp"

#include <cstdint>

namespace pocket::media {

struct X5IspLiveStats {
    bool hist_ok = false, exposure_ok = false, awb_ok = false, cproc_ok = false;
    double cproc_contrast = 0, cproc_saturation = 0;
    std::uint32_t hist_bins_sum = 0;
    int cproc_mode = -1;
    bool ae_roi_ok = false;
    bool ae_zone_ok = false;
    bool nr2d_ok = false;
    bool nr3d_ok = false;
    bool wdr_ok = false;
};

// Keep calls on the ISP owner thread and within the camera's open lifetime.
class X5IspBackend final : public IspHardwareBackend {
public:
    explicit X5IspBackend(std::int64_t isp_handle);
    IspCapabilities discover() override;
    bool read(IspParam param, double& out) override;
    bool write(IspParam param, double value) override;
    bool restore_hardware_state() override;
    X5IspLiveStats read_live_stats();

private:
    std::int64_t isp_handle_;
    bool has_initial_cproc_ = false;
    bool mode_overridden_ = false;
    int initial_cproc_mode_ = -1;
};

}  // namespace pocket::media
