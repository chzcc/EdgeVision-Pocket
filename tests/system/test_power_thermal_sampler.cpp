#include "system/power_thermal_sampler.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace {
namespace fs = std::filesystem;
using pocket::system::PowerThermalSampler;

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << __LINE__ << ": " #condition "\n"; std::abort(); \
} } while (false)

struct Fixture {
    const fs::path root = fs::temp_directory_path() / ("pocket-power-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));

    Fixture() { CHECK(fs::create_directory(root)); }
    ~Fixture() {
        std::error_code ignored;
        fs::remove_all(root, ignored);
    }

    void write(const fs::path& path, const char* text) const {
        fs::create_directories((root / path).parent_path());
        std::ofstream out(root / path);
        out << text;
        CHECK(out.good());
    }
};
}  // namespace

int main() {
    const Fixture files;
    PowerThermalSampler sampler(files.root);
    auto sample = sampler.sample();
    CHECK(!sample.cpu_percent && !sample.cpu_freq_khz && !sample.bpu_ratio &&
          !sample.soc_temp_c && !sample.power_w);

    const fs::path cpu = "proc/stat";
    const fs::path frequency = "sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq";
    const fs::path ratio = "sys/devices/system/bpu/bpu0/ratio";
    const fs::path power = "sys/class/hwmon/hwmon1/power1_input";
    files.write(cpu, "cpu 100 0 50 200 10 1 2 3 5 0\ncpu0 1 2 3 4\n");
    files.write(frequency, "1500000\n");
    files.write("sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq", "900000\n");
    files.write(ratio, "32.5%\n");
    files.write("sys/class/thermal/thermal_zone0/temp", "42125\n");
    files.write("sys/class/thermal/thermal_zone1/temp", "51250\n");
    files.write("sys/class/thermal/thermal_zone2/temp", "invalid\n");
    files.write(power, "2250000\n");
    sample = sampler.sample();
    CHECK(!sample.cpu_percent && sample.cpu_freq_khz == 1500000 && sample.bpu_ratio == 32.5);
    CHECK(sample.soc_temp_c == 51.25 && sample.power_w == 2.25);

    files.write(cpu, "cpu 110 0 55 220 15 1 2 3 9 0\n");
    files.write(frequency, "1500000 invalid\n");
    files.write(ratio, "101%\n");
    files.write(power, "2250000bad\n");
    sample = sampler.sample();
    CHECK(sample.cpu_percent && std::abs(*sample.cpu_percent - 37.5) < 1e-12);
    CHECK(sample.cpu_freq_khz == 900000 && !sample.bpu_ratio && sample.soc_temp_c == 51.25);
    CHECK(!sample.power_w);
    CHECK(!sampler.sample().cpu_percent);  // no counter progress

    files.write(cpu, "cpu 1 0 0 2\n");
    CHECK(!sampler.sample().cpu_percent);  // counter reset
    files.write(cpu, "cpu 1 0 0 -3\n");
    CHECK(!sampler.sample().cpu_percent);  // malformed
    files.write(cpu, "cpu 2 0 0 2\n");
    files.write(power, "0\n");
    sample = sampler.sample();
    CHECK(sample.cpu_percent == 100.0 && sample.power_w == 0.0);
}
