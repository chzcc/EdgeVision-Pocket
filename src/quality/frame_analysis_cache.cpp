#include "quality/frame_analysis_cache.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace pocket::quality {
namespace {

struct TileSum {
    std::uint64_t luma = 0, gradient = 0, count = 0, edges = 0;
};

}  // namespace

void FrameAnalysisCache::prepare(int width, int height) {
    if (width <= 0 || height <= 0) throw std::invalid_argument("invalid luma dimensions");
    const int cols = 1 + (width - 1) / 4;
    const int rows = 1 + (height - 1) / 4;
    const auto count = static_cast<std::uint64_t>(cols) * rows;
    if (count > pyramid_.max_size()) throw std::length_error("luma pyramid is too large");
    pyramid_.resize(static_cast<std::size_t>(count));
    width_ = width;
    height_ = height;
    pyramid_width_ = cols;
    pyramid_height_ = rows;
    ready_ = has_previous_ = false;
    difference_ = 0;
    mean_luma_ = 0;
    tiles_ = {};
}

bool FrameAnalysisCache::analyze(const std::uint8_t* luma, int stride) {
    has_previous_ = ready_;
    ready_ = false;
    if (!luma || width_ == 0 || stride < width_ || height_ > std::numeric_limits<std::ptrdiff_t>::max() / stride) {
        has_previous_ = false;
        return false;
    }
    std::array<TileSum, tile_cols * tile_rows> sums{};
    std::uint64_t total_luma = 0;
    difference_ = 0;
    for (int y = 0; y < pyramid_height_; ++y) {
        const auto tile_y = std::int64_t{y} * tile_rows / pyramid_height_;
        const int rows = std::min(4, height_ - 4 * y);
        for (int x = 0; x < pyramid_width_; ++x) {
            const int cols = std::min(4, width_ - 4 * x);
            unsigned sum = 0;
            for (int dy = 0; dy < rows; ++dy) {
                const auto* row = luma + static_cast<std::ptrdiff_t>(4 * y + dy) * stride + 4 * x;
                for (int dx = 0; dx < cols; ++dx) sum += row[dx];
            }
            const auto index = static_cast<std::size_t>(y) * pyramid_width_ + x;
            const auto value = static_cast<std::uint8_t>(sum / (cols * rows));
            if (has_previous_) difference_ += std::abs(int(value) - pyramid_[index]);
            pyramid_[index] = value;

            const auto tile_x = std::int64_t{x} * tile_cols / pyramid_width_;
            auto& tile = sums[tile_y * tile_cols + tile_x];
            tile.luma += sum;
            tile.count += cols * rows;
            if (x > 0) {
                tile.gradient += std::abs(int(value) - pyramid_[index - 1]);
                ++tile.edges;
            }
            if (y > 0) {
                tile.gradient += std::abs(int(value) - pyramid_[index - pyramid_width_]);
                ++tile.edges;
            }
            total_luma += sum;
        }
    }
    for (std::size_t i = 0; i < sums.size(); ++i) {
        const auto& tile = sums[i];
        tiles_[i] = {tile.count ? static_cast<float>(tile.luma) / tile.count : 0.0f,
                     tile.edges ? static_cast<float>(tile.gradient) / tile.edges : 0.0f};
    }
    mean_luma_ = static_cast<float>(total_luma) / (static_cast<double>(width_) * height_);
    ready_ = true;
    return true;
}

bool FrameAnalysisCache::detects_motion(unsigned threshold) const {
    return has_previous_ && difference_ != 0 && difference_ / pyramid_.size() >= threshold;
}

}  // namespace pocket::quality
