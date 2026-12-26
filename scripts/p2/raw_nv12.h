#ifndef EVP2_RAW_NV12_H
#define EVP2_RAW_NV12_H

#include <stddef.h>
#include <stdint.h>

/* The two green sites are confirmed. Red and blue order needs a color target. */
#define P2_RAW_RGGB 0
#define P2_RAW_GRBG 1
#define P2_RAW_GBRG 2
#define P2_RAW_BGGR 3
#ifndef P2_RAW_BAYER
#define P2_RAW_BAYER P2_RAW_GBRG
#endif
#ifndef P2_RAW_BLACK
#define P2_RAW_BLACK 64
#endif
#if P2_RAW_BAYER < 0 || P2_RAW_BAYER > 3 || P2_RAW_BLACK < 0 || P2_RAW_BLACK >= 1023
#error Invalid RAW10 Bayer order or black level
#endif

enum { RAW_WIDTH = 3840, RAW_HEIGHT = 2160, RAW_LEVELS = 1024,
       RAW_OUT_WIDTH = RAW_WIDTH / 3, RAW_OUT_HEIGHT = RAW_HEIGHT / 3 };

/* Each tile starts on an even row and column. The red site determines all four. */
static inline void raw_tile(const uint16_t *top, const uint16_t *bottom,
                            unsigned *r, unsigned *g, unsigned *b) {
    const uint16_t *red_row = P2_RAW_BAYER < 2 ? top : bottom;
    const uint16_t *blue_row = P2_RAW_BAYER < 2 ? bottom : top;
    const unsigned red_col = P2_RAW_BAYER & 1;
    *r = red_row[red_col] & 1023u;
    *b = blue_row[1 - red_col] & 1023u;
    *g = ((red_row[1 - red_col] & 1023u) + (blue_row[red_col] & 1023u) + 1) / 2;
}

static inline unsigned raw_linear(unsigned value) {
    return value > P2_RAW_BLACK ? value - P2_RAW_BLACK : 0;
}

/* Map linear sensor values to an approximate square-root tone curve. */
static void raw_curve(uint8_t table[RAW_LEVELS], unsigned gain) {
    unsigned output = 0;
    for (unsigned value = 0; value < RAW_LEVELS; ++value) {
        unsigned target = raw_linear(value) * gain;
        while (output < 255 && (output + 1) * (output + 1) <= target)
            ++output;
        table[value] = (uint8_t)output;
    }
}

static unsigned raw_balance(unsigned gain, unsigned green, unsigned channel) {
    if (!channel || !green) return gain;
    uint64_t adjusted = (uint64_t)gain * green / channel;
    if (adjusted < gain / 2) return gain / 2;
    if (adjusted > gain * 3) return gain * 3;
    return (unsigned)adjusted;
}

static void raw_tables(const uint16_t *pixels, uint8_t table[3][RAW_LEVELS]) {
    unsigned histogram[RAW_LEVELS] = {0};
    unsigned count = 0, red = 0, green = 0, blue = 0;
    /* Sparse neutral-world estimate. Exclude clipped highlights from white balance. */
    for (int y = 24; y < RAW_HEIGHT; y += 48) {
        const uint16_t *row = pixels + y * RAW_WIDTH;
        for (int x = 24; x < RAW_WIDTH; x += 48) {
            unsigned r, g, b;
            raw_tile(row + x, row + x + RAW_WIDTH, &r, &g, &b);
            ++histogram[g];
            ++count;
            if (r < 1000 && g < 1000 && b < 1000) {
                red += raw_linear(r);
                green += raw_linear(g);
                blue += raw_linear(b);
            }
        }
    }
    unsigned median = 0, seen = histogram[0];
    while (seen < (count + 1) / 2) seen += histogram[++median];
    unsigned level = raw_linear(median);
    /* Target a displayed midtone of 128. Bound amplification in dark scenes. */
    if (level < 64) level = 64;
    if (level > 512) level = 512;
    unsigned gain = 128u * 128u / level;
    raw_curve(table[0], raw_balance(gain, green, red));
    raw_curve(table[1], gain);
    raw_curve(table[2], raw_balance(gain, green, blue));
}

/* The caller owns cache synchronization and both SDK buffer leases. */
static int raw_nv12(const hb_mem_graphic_buf_t *raw, hb_mem_graphic_buf_t *dst) {
    if (!raw || !dst || raw->plane_cnt != 1 || raw->width != RAW_WIDTH ||
        raw->height != RAW_HEIGHT || raw->stride != RAW_WIDTH * 2 ||
        raw->size[0] < RAW_WIDTH * RAW_HEIGHT * 2 || !raw->virt_addr[0] ||
        ((uintptr_t)raw->virt_addr[0] & 1u) ||
        dst->format != MEM_PIX_FMT_NV12 || dst->plane_cnt != 2 ||
        dst->width != RAW_OUT_WIDTH || dst->height != RAW_OUT_HEIGHT ||
        dst->stride < RAW_OUT_WIDTH || !dst->virt_addr[0] || !dst->virt_addr[1])
        return -1;
    const size_t stride = (size_t)dst->stride;
    if (dst->size[0] < (RAW_OUT_HEIGHT - 1) * stride + RAW_OUT_WIDTH ||
        dst->size[1] < (RAW_OUT_HEIGHT / 2 - 1) * stride + RAW_OUT_WIDTH)
        return -1;

    const uint16_t *pixels = (const uint16_t *)raw->virt_addr[0];
    uint8_t table[3][RAW_LEVELS];
    raw_tables(pixels, table);
    /* A 6x6 block yields 2x2 luma samples and one chroma pair. Offsets 0 and 4
       keep each 2x2 Bayer tile on the same phase despite the odd scale factor. */
#ifdef _OPENMP
    /* Each worker owns a disjoint pair of Y rows and the corresponding UV row. */
#pragma omp parallel for num_threads(4) schedule(static)
#endif
    for (int y = 0; y < RAW_OUT_HEIGHT; y += 2) {
        const uint16_t *rows = pixels + 3 * y * RAW_WIDTH;
        /* This mount is inverted. Rotate after Bayer decoding and before
           VSE splits preview/detection. Keep U and V in NV12 order. */
        const int out_y = RAW_OUT_HEIGHT - 2 - y;
        uint8_t *luma = dst->virt_addr[0] + out_y * stride;
        uint8_t *uv = dst->virt_addr[1] + (out_y / 2) * stride;
        for (int x = 0; x < RAW_OUT_WIDTH; x += 2) {
            const int out_x = RAW_OUT_WIDTH - 2 - x;
            unsigned sum_r = 0, sum_g = 0, sum_b = 0;
            for (int dy = 0; dy < 2; ++dy) {
                const uint16_t *top = rows + 4 * dy * RAW_WIDTH + 3 * x;
                for (int dx = 0; dx < 2; ++dx) {
                    unsigned r, g, b;
                    raw_tile(top + 4 * dx, top + 4 * dx + RAW_WIDTH, &r, &g, &b);
                    r = table[0][r];
                    g = table[1][g];
                    b = table[2][b];
                    luma[(1 - dy) * stride + out_x + (1 - dx)] =
                        16 + ((66 * r + 129 * g + 25 * b + 128) >> 8);
                    sum_r += r;
                    sum_g += g;
                    sum_b += b;
                }
            }
            /* BT.601 limited range, averaging four pixels before rounding. */
            uv[out_x] = (128 * 1024 + 512 + 112 * sum_b - 38 * sum_r - 74 * sum_g) >> 10;
            uv[out_x + 1] = (128 * 1024 + 512 + 112 * sum_r - 94 * sum_g - 18 * sum_b) >> 10;
        }
    }
    return 0;
}

#endif
