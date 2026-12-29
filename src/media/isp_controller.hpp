#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <utility>

namespace pocket::media {

enum class IspParam {
    AeBiasEv, ExposureUs, AnalogGain, AwbRgain, AwbBgain, Contrast, Saturation, Sharpness,
    Denoise2d, Denoise3d
};

struct IspParamRange { double min_val = 0.0, max_val = 0.0; bool supported = false; };
struct IspCapabilities {
    bool read_stats = false, read_afm = false;
    std::map<IspParam, IspParamRange> params;
};
struct IspApplyResult {
    bool ok = false, rolled_back = false, locked_out = false;
    double readback = 0.0;
    std::string reason;
};

class IspHardwareBackend {
public:
    virtual ~IspHardwareBackend() = default;
    virtual IspCapabilities discover() = 0;
    virtual bool read(IspParam param, double& out) = 0;
    virtual bool write(IspParam param, double value) = 0;
};

// Use one controller per device and serialize calls on the device owner thread.
class IspController {
public:
    explicit IspController(IspHardwareBackend& backend, std::set<IspParam> allowlist = {},
                           double tolerance = 1e-6)
        : backend_(backend), allowlist_(std::move(allowlist)),
          tolerance_(std::isfinite(tolerance) && tolerance >= 0 ? tolerance : 0.0) {}
    IspController(const IspController&) = delete;
    IspController& operator=(const IspController&) = delete;

    bool snapshot_baseline() {
        if (locked_out_ || modified()) return false;
        writes_enabled_ = false;
        baseline_.clear();
        capabilities_ = backend_.discover();
        std::map<IspParam, Baseline> snapshot;
        for (const auto param : allowlist_) {
            const auto range = capabilities_.params.find(param);
            if (range == capabilities_.params.end() || !range->second.supported) continue;
            const auto& bounds = range->second;
            double value = 0.0;
            if (!std::isfinite(bounds.min_val) || !std::isfinite(bounds.max_val) ||
                bounds.min_val > bounds.max_val || !backend_.read(param, value) ||
                !std::isfinite(value) || value < bounds.min_val || value > bounds.max_val) return false;
            snapshot.emplace(param, Baseline{value, false});
        }
        baseline_ = std::move(snapshot);
        return !baseline_.empty();
    }

    bool enable_writes(bool enabled) {
        writes_enabled_ = enabled && !locked_out_ && !baseline_.empty();
        return !enabled || writes_enabled_;
    }

    const IspCapabilities& capabilities() const { return capabilities_; }
    bool locked_out() const { return locked_out_; }

    IspApplyResult apply(IspParam param, double value) {
        IspApplyResult result;
        result.locked_out = locked_out_;
        const auto entry = baseline_.find(param);
        if (locked_out_) result.reason = "controller locked out";
        else if (!writes_enabled_) result.reason = "writes disabled";
        else if (entry == baseline_.end()) result.reason = "parameter is unsupported or not allowlisted";
        else if (!std::isfinite(value)) result.reason = "non-finite value";
        else {
            const auto& range = capabilities_.params.at(param);
            const double requested = std::clamp(value, range.min_val, range.max_val);
            auto& baseline = entry->second;
            baseline.modified = true;
            if (write_verified(param, requested, result.readback)) {
                baseline.modified = result.readback != baseline.value;
                result.ok = true;
            } else {
                result.rolled_back = restore(param, baseline, result.readback);
                result.locked_out = locked_out_;
                result.reason = locked_out_ ? "rollback verification failed"
                                            : "write or readback verification failed";
            }
        }
        return result;
    }

    bool restore_all_baseline() {
        writes_enabled_ = false;
        if (locked_out_) return false;
        for (auto& entry : baseline_) {
            double readback = 0.0;
            if (entry.second.modified && !restore(entry.first, entry.second, readback)) return false;
        }
        return true;
    }

private:
    struct Baseline { double value; bool modified; };

    bool modified() const {
        return std::any_of(baseline_.begin(), baseline_.end(),
                           [](const auto& entry) { return entry.second.modified; });
    }

    bool write_verified(IspParam param, double value, double& readback) {
        // Backend failures, including exceptions after a partial write, require rollback.
        try {
            return backend_.write(param, value) && backend_.read(param, readback) &&
                   std::isfinite(readback) && std::abs(readback - value) <= tolerance_;
        } catch (...) {
            return false;
        }
    }

    bool restore(IspParam param, Baseline& baseline, double& readback) {
        if (write_verified(param, baseline.value, readback)) {
            baseline.modified = false;
            return true;
        }
        writes_enabled_ = false;
        locked_out_ = true;
        return false;
    }

    IspHardwareBackend& backend_;
    const std::set<IspParam> allowlist_;
    const double tolerance_;
    IspCapabilities capabilities_{};
    std::map<IspParam, Baseline> baseline_;
    bool writes_enabled_ = false;
    bool locked_out_ = false;
};

}  // namespace pocket::media
