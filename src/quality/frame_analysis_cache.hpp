#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace pocket::quality {

struct LumaTile {
    float mean_luma = 0;
    float mean_gradient = 0;
};

class FrameAnalysisCache {
public:
    static constexpr int tile_cols = 16;
    static constexpr int tile_rows = 12;

    void prepare(int width, int height);
    bool analyze(const std::uint8_t* luma, int stride);
    int pyramid_width() const { return pyramid_width_; }
    int pyramid_height() const { return pyramid_height_; }
    const std::vector<std::uint8_t>& pyramid() const { return pyramid_; }
    const std::array<LumaTile, tile_cols * tile_rows>& tiles() const { return tiles_; }
    bool has_previous() const { return has_previous_; }
    bool is_static() const { return has_previous_ && difference_ == 0; }
    bool detects_motion(unsigned threshold = 6) const;
    float mean_luma() const { return mean_luma_; }

private:
    int width_ = 0, height_ = 0;
    int pyramid_width_ = 0, pyramid_height_ = 0;
    bool ready_ = false, has_previous_ = false;
    std::uint64_t difference_ = 0;
    float mean_luma_ = 0;
    std::vector<std::uint8_t> pyramid_;
    std::array<LumaTile, tile_cols * tile_rows> tiles_{};
};

}  // namespace pocket::quality
