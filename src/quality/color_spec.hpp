#pragma once

#include <initializer_list>
#include <optional>
#include <string_view>

namespace pocket::quality {

enum class ColorMatrix { Unknown, Bt601, Bt709 };
enum class ColorRange { Unknown, Limited, Full };
struct ColorSpec {
    ColorMatrix matrix{ColorMatrix::Unknown};
    ColorRange range{ColorRange::Unknown};
};

enum class ColorProfile { Standard, Flat, CinemaWarm, Portrait };
enum class ColorRangeMode { Auto, Limited, Full };

struct ColorConfig {
    ColorProfile profile{ColorProfile::Standard};
    ColorSpec input{};
    ColorSpec output{};
    bool split_preview{false};
    float split_ratio{0.5f};
    float sharpen_amount{0.0f};
    int coring_threshold{6};
};

constexpr std::string_view color_profile_name(ColorProfile profile) {
    switch (profile) {
        case ColorProfile::Standard: return "standard";
        case ColorProfile::Flat: return "flat";
        case ColorProfile::CinemaWarm: return "cinema_warm";
        case ColorProfile::Portrait: return "portrait";
    }
    return {};
}

constexpr std::optional<ColorProfile> parse_color_profile(std::string_view name) {
    for (const auto profile : {ColorProfile::Standard, ColorProfile::Flat,
                               ColorProfile::CinemaWarm, ColorProfile::Portrait}) {
        if (name == color_profile_name(profile)) return profile;
    }
    return std::nullopt;
}

constexpr std::string_view color_range_mode_name(ColorRangeMode mode) {
    switch (mode) {
        case ColorRangeMode::Auto: return "auto";
        case ColorRangeMode::Limited: return "limited";
        case ColorRangeMode::Full: return "full";
    }
    return {};
}

constexpr std::optional<ColorRangeMode> parse_color_range_mode(std::string_view name) {
    for (const auto mode : {ColorRangeMode::Auto, ColorRangeMode::Limited, ColorRangeMode::Full}) {
        if (name == color_range_mode_name(mode)) return mode;
    }
    return std::nullopt;
}

constexpr bool operator==(const ColorConfig& a, const ColorConfig& b) {
    return a.profile == b.profile && a.input.matrix == b.input.matrix &&
           a.input.range == b.input.range && a.output.matrix == b.output.matrix &&
           a.output.range == b.output.range && a.split_preview == b.split_preview &&
           a.split_ratio == b.split_ratio && a.sharpen_amount == b.sharpen_amount &&
           a.coring_threshold == b.coring_threshold;
}

}  // namespace pocket::quality
