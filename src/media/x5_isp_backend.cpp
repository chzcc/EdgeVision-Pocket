#include "media/x5_isp_backend.hpp"

#include <hbn_isp_api.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numeric>

namespace pocket::media {
namespace {

constexpr double cproc_min = 0.0;
constexpr double cproc_max = 1.999;
using CprocField = float32_t hbn_isp_cproc_manual_attr_t::*;

CprocField cproc_field(IspParam param) {
    if (param == IspParam::Contrast) return &hbn_isp_cproc_manual_attr_t::contrast;
    if (param == IspParam::Saturation) return &hbn_isp_cproc_manual_attr_t::saturation;
    return nullptr;
}

bool in_cproc_range(double value) {
    return std::isfinite(value) && value >= cproc_min && value <= cproc_max;
}

bool manual_cproc(const hbn_isp_cproc_attr_t& attr) {
    return attr.mode == HBN_ISP_MODE_MANUAL;
}

}  // namespace

X5IspBackend::X5IspBackend(std::int64_t isp_handle) : isp_handle_(isp_handle) {}

IspCapabilities X5IspBackend::discover() {
    IspCapabilities capabilities;
    capabilities.params = {{IspParam::Contrast, {cproc_min, cproc_max, false}},
                           {IspParam::Saturation, {cproc_min, cproc_max, false}},
                           {IspParam::Sharpness, {}}};
    if (!isp_handle_) return capabilities;
    const auto handle = static_cast<hbn_vnode_handle_t>(isp_handle_);
    const auto stats = read_live_stats();
    capabilities.read_stats = stats.hist_ok || stats.exposure_ok || stats.awb_ok || stats.cproc_ok;
    hbn_isp_ee_attr_t ee{};
    // EE provides multiple directional gains and curves without a verified scalar range.
    (void)hbn_isp_get_ee_attr(handle, &ee);
    hbn_isp_cproc_attr_t cproc{};
    if (stats.cproc_ok && hbn_isp_get_cproc_attr(handle, &cproc) == 0 && manual_cproc(cproc)) {
        capabilities.params.at(IspParam::Contrast).supported = in_cproc_range(cproc.manual_attr.contrast);
        capabilities.params.at(IspParam::Saturation).supported = in_cproc_range(cproc.manual_attr.saturation);
    }
    return capabilities;
}

bool X5IspBackend::read(IspParam param, double& out) {
    const auto field = cproc_field(param);
    if (!isp_handle_ || !field) return false;
    hbn_isp_cproc_attr_t attr{};
    if (hbn_isp_get_cproc_attr(static_cast<hbn_vnode_handle_t>(isp_handle_), &attr) != 0 ||
        !in_cproc_range(attr.manual_attr.*field)) return false;
    out = attr.manual_attr.*field;
    return true;
}

bool X5IspBackend::write(IspParam param, double value) {
    const auto field = cproc_field(param);
    if (!isp_handle_ || !field || !std::isfinite(value)) return false;
    const auto handle = static_cast<hbn_vnode_handle_t>(isp_handle_);
    hbn_isp_cproc_attr_t attr{};
    if (hbn_isp_get_cproc_attr(handle, &attr) != 0 || !manual_cproc(attr) ||
        !in_cproc_range(attr.manual_attr.*field)) return false;
    attr.manual_attr.*field = static_cast<float32_t>(std::clamp(value, cproc_min, cproc_max));
    return hbn_isp_set_cproc_attr(handle, &attr) == 0;
}

X5IspLiveStats X5IspBackend::read_live_stats() {
    X5IspLiveStats stats;
    if (!isp_handle_) return stats;
    const auto handle = static_cast<hbn_vnode_handle_t>(isp_handle_);
    hbn_isp_cproc_attr_t cproc{};
    hbn_isp_exposure_attr_t exposure{};
    hbn_isp_awb_attr_t awb{};
    hbn_isp_hist_sta_t hist{};
    stats.cproc_ok = hbn_isp_get_cproc_attr(handle, &cproc) == 0;
    if (stats.cproc_ok) {
        if (std::isfinite(cproc.manual_attr.contrast)) stats.cproc_contrast = cproc.manual_attr.contrast;
        if (std::isfinite(cproc.manual_attr.saturation)) stats.cproc_saturation = cproc.manual_attr.saturation;
    }
    stats.exposure_ok = hbn_isp_get_exposure_attr(handle, &exposure) == 0;
    stats.awb_ok = hbn_isp_get_awb_attr(handle, &awb) == 0;
    stats.hist_ok = hbn_isp_get_hist_sta(handle, &hist) == 0;
    if (stats.hist_ok) {
        const auto sum = std::accumulate(std::begin(hist.bins), std::end(hist.bins), std::uint64_t{0});
        stats.hist_bins_sum = static_cast<std::uint32_t>(
            std::min<std::uint64_t>(sum, std::numeric_limits<std::uint32_t>::max()));
    }
    return stats;
}

}  // namespace pocket::media
