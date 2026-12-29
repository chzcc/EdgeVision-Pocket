#include "media/isp_controller.hpp"

#include <cstdlib>
#include <iostream>
#include <map>
#include <stdexcept>

namespace {
using namespace pocket::media;

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << __LINE__ << ": " << #condition << '\n'; std::exit(1); \
} } while (false)

enum class Restore { succeeds, fails, throws };

class Backend : public IspHardwareBackend {
public:
    IspCapabilities discover() override {
        CHECK(!manual);
        return {true, false, {{IspParam::Contrast, {0, 2, true}}, {IspParam::Saturation, {0, 2, true}}}};
    }

    bool read(IspParam param, double& out) override {
        out = values.at(param);
        return true;
    }

    bool write(IspParam param, double value) override {
        manual = true;
        values.at(param) = value;
        return !fail_apply || value == 1;
    }

    bool restore_hardware_state() override {
        ++restores;
        CHECK(manual && values.at(IspParam::Contrast) == 1 && values.at(IspParam::Saturation) == 1);
        if (restore_result == Restore::throws) throw std::runtime_error("mode readback failed");
        if (restore_result == Restore::fails) return false;
        manual = false;
        return true;
    }

    Restore restore_result = Restore::succeeds;
    bool fail_apply = false;
    bool manual = false;
    int restores = 0;

private:
    std::map<IspParam, double> values{{IspParam::Contrast, 1}, {IspParam::Saturation, 1}};
};

void restore_all(Restore outcome) {
    Backend backend;
    IspController controller(backend, {IspParam::Contrast, IspParam::Saturation});
    CHECK(controller.snapshot_baseline() && controller.enable_writes(true));
    CHECK(controller.apply(IspParam::Contrast, 1.25).ok);
    CHECK(controller.apply(IspParam::Saturation, 1.5).ok);
    CHECK(backend.manual && backend.restores == 0);
    backend.restore_result = outcome;
    const bool success = outcome == Restore::succeeds;
    CHECK(controller.restore_all_baseline() == success);
    CHECK(backend.restores == 1 && backend.manual == !success);
    CHECK(controller.locked_out() == !success);
    CHECK(!controller.apply(IspParam::Contrast, 1.5).ok);
    CHECK(controller.enable_writes(true) == success);
}

void failed_apply(Restore outcome) {
    Backend backend;
    IspController controller(backend, {IspParam::Contrast});
    CHECK(controller.snapshot_baseline() && controller.enable_writes(true));
    backend.fail_apply = true;
    backend.restore_result = outcome;
    const bool success = outcome == Restore::succeeds;
    const auto result = controller.apply(IspParam::Contrast, 1.25);
    CHECK(!result.ok && result.readback == 1 && result.rolled_back == success);
    CHECK(backend.restores == 1 && backend.manual == !success);
    CHECK(result.locked_out == !success && controller.locked_out() == !success);
    CHECK(result.reason == (success ? "write or readback verification failed" : "hardware mode restore failed"));
    CHECK(controller.enable_writes(true) == success);
}

void failed_apply_with_other_parameter_modified() {
    Backend backend;
    IspController controller(backend, {IspParam::Contrast, IspParam::Saturation});
    CHECK(controller.snapshot_baseline() && controller.enable_writes(true));
    CHECK(controller.apply(IspParam::Saturation, 1.5).ok);
    backend.fail_apply = true;
    const auto result = controller.apply(IspParam::Contrast, 1.25);
    CHECK(!result.ok && result.rolled_back && !result.locked_out);
    CHECK(backend.restores == 0 && backend.manual);
    CHECK(controller.restore_all_baseline() && backend.restores == 1 && !backend.manual);
}

void resnapshot_after_baseline_write() {
    Backend backend;
    IspController controller(backend, {IspParam::Contrast});
    CHECK(controller.snapshot_baseline() && controller.enable_writes(true));
    CHECK(controller.apply(IspParam::Contrast, 1).ok && backend.manual);
    CHECK(controller.snapshot_baseline() && backend.restores == 1 && !backend.manual);
}
}  // namespace

int main() {
    for (const auto outcome : {Restore::succeeds, Restore::fails, Restore::throws}) {
        restore_all(outcome);
        failed_apply(outcome);
    }
    failed_apply_with_other_parameter_modified();
    resnapshot_after_baseline_write();
}
