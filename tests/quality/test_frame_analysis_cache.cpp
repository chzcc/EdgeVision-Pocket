#include "quality/frame_analysis_cache.hpp"

#include <array>

int main() {
    pocket::quality::FrameAnalysisCache cache;
    cache.prepare(8, 4);
    std::array<std::uint8_t, 44> luma{};
    luma.fill(255);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 8; ++x) luma[y * 11 + x] = y * 8 + x;
    }
    const auto* storage = cache.pyramid().data();
    if (!cache.analyze(luma.data(), 11) || cache.pyramid_width() != 2 || cache.pyramid_height() != 1 ||
        cache.pyramid()[0] != 13 || cache.pyramid()[1] != 17 || cache.has_previous() ||
        cache.tiles()[0].mean_luma != 13.5f || cache.tiles()[8].mean_gradient != 4) return 1;
    if (!cache.analyze(luma.data(), 11) || !cache.is_static() || cache.detects_motion()) return 2;
    luma.fill(160);
    if (!cache.analyze(luma.data(), 11) || cache.is_static() || !cache.detects_motion() ||
        cache.pyramid().data() != storage || cache.mean_luma() != 160) return 3;
    if (cache.analyze(luma.data(), 7) || !cache.analyze(luma.data(), 11) || cache.has_previous()) return 4;
    cache.prepare(640, 360);
    return cache.pyramid_width() == 160 && cache.pyramid_height() == 90 ? 0 : 5;
}
