#include "system/power_thermal_sampler.hpp"

#include <charconv>
#include <cmath>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace pocket::system {
namespace {
namespace fs = std::filesystem;

template<class Integer>
std::optional<Integer> parse_integer(const std::string& word) {
    Integer value{};
    const auto end = word.data() + word.size();
    const auto parsed = std::from_chars(word.data(), end, value);
    if (parsed.ec != std::errc{} || parsed.ptr != end) return std::nullopt;
    return value;
}

template<class Integer>
std::optional<Integer> read_integer(const fs::path& path) {
    std::ifstream file(path);
    std::string word;
    if (!(file >> word)) return std::nullopt;
    file >> std::ws;
    if (!file.eof() || file.bad()) return std::nullopt;
    return parse_integer<Integer>(word);
}

std::optional<double> read_ratio(const fs::path& path) {
    std::ifstream file(path);
    file.imbue(std::locale::classic());
    double ratio{};
    if (!(file >> ratio) || !std::isfinite(ratio) || ratio < 0 || ratio > 100) return std::nullopt;
    file >> std::ws;
    if (file.peek() == '%') {
        file.get();
        file >> std::ws;
    }
    if (!file.eof() || file.bad()) return std::nullopt;
    return ratio;
}

template<class Visit>
void visit_directory(const fs::path& path, Visit visit) {
    std::error_code error;
    for (fs::directory_iterator entry(path, error), end; !error && entry != end; entry.increment(error)) {
        visit(entry->path(), entry->path().filename().string());
    }
}

bool starts_with(std::string_view name, std::string_view prefix) {
    return name.substr(0, prefix.size()) == prefix;
}

bool power_input(std::string_view name) {
    constexpr std::string_view suffix = "_input";
    if (name.size() <= 5 + suffix.size() || !starts_with(name, "power") ||
        name.substr(name.size() - suffix.size()) != suffix) return false;
    for (const char digit : name.substr(5, name.size() - 5 - suffix.size())) {
        if (digit < '0' || digit > '9') return false;
    }
    return true;
}
}  // namespace

PowerThermalSampler::PowerThermalSampler(fs::path root)
    : root_(root.empty() ? fs::path("/") : std::move(root)) {}

std::optional<double> PowerThermalSampler::cpu_percent() {
    std::ifstream file(root_ / "proc/stat");
    std::string line, word;
    if (!std::getline(file, line)) return std::nullopt;
    std::istringstream fields(line);
    if (!(fields >> word) || word != "cpu") return std::nullopt;
    CpuTimes times{};
    std::size_t index = 0;
    while (fields >> word) {
        const auto value = parse_integer<std::uint64_t>(word);
        if (!value) return std::nullopt;
        // guest and guest_nice are already included in user and nice.
        if (index < times.size()) times[index] = *value;
        ++index;
    }
    if (index < 4) return std::nullopt;
    const auto previous = std::exchange(previous_cpu_, times);
    if (!previous) return std::nullopt;
    double idle = 0, busy = 0;
    for (std::size_t i = 0; i < times.size(); ++i) {
        if (times[i] < (*previous)[i]) return std::nullopt;
        const double delta = static_cast<double>(times[i] - (*previous)[i]);
        (i == 3 || i == 4 ? idle : busy) += delta;
    }
    if (idle + busy == 0) return std::nullopt;
    return 100 * (busy / (idle + busy));
}

PowerThermalSample PowerThermalSampler::sample() {
    PowerThermalSample result;
    result.cpu_percent = cpu_percent();
    const auto cpu = root_ / "sys/devices/system/cpu";
    result.cpu_freq_khz = read_integer<std::uint64_t>(cpu / "cpufreq/policy0/scaling_cur_freq");
    if (!result.cpu_freq_khz) {
        result.cpu_freq_khz = read_integer<std::uint64_t>(cpu / "cpu0/cpufreq/scaling_cur_freq");
    }
    result.bpu_ratio = read_ratio(root_ / "sys/devices/system/bpu/bpu0/ratio");
    visit_directory(root_ / "sys/class/thermal", [&](const fs::path& zone, std::string_view name) {
        if (!starts_with(name, "thermal_zone")) return;
        const auto temp = read_integer<std::int64_t>(zone / "temp");
        if (temp && (!result.soc_temp_c || *temp / 1000.0 > *result.soc_temp_c)) {
            result.soc_temp_c = *temp / 1000.0;
        }
    });
    // Multiple readings may describe overlapping rails. Use the first valid channel by path.
    fs::path power_path;
    visit_directory(root_ / "sys/class/hwmon", [&](const fs::path& device, std::string_view name) {
        if (!starts_with(name, "hwmon")) return;
        visit_directory(device, [&](const fs::path& channel, std::string_view channel_name) {
            if (!power_input(channel_name) || (!power_path.empty() && channel >= power_path)) return;
            if (const auto power = read_integer<std::uint64_t>(channel)) {
                power_path = channel;
                result.power_w = *power / 1e6;
            }
        });
    });
    return result;
}

}  // namespace pocket::system
