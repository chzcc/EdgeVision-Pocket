#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>

namespace pocket::system {

struct PowerThermalSample {
    std::optional<double> cpu_percent;
    std::optional<std::uint64_t> cpu_freq_khz;
    std::optional<double> bpu_ratio;
    std::optional<double> soc_temp_c;
    std::optional<double> power_w;
};

class PowerThermalSampler {
public:
    explicit PowerThermalSampler(std::filesystem::path root = "");
    PowerThermalSample sample();

private:
    using CpuTimes = std::array<std::uint64_t, 8>;
    std::optional<double> cpu_percent();

    std::filesystem::path root_;
    std::optional<CpuTimes> previous_cpu_;
};

}  // namespace pocket::system
