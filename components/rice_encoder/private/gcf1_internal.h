#pragma once
#include "rice_encoder.h"
#include <string.h>

// Read previously visited samples in either a source image or a decoded-domain image.
static inline unsigned predict(const uint8_t *pixel, int x, int y, int width,
                               unsigned mode, unsigned shift)
{
    if (mode == RICE_NONE) return 0;
    if (!y) return x ? pixel[-1] >> shift : 0;
    if (!x || mode == RICE_ABOVE) return pixel[-width] >> shift;
    const int l = pixel[-1] >> shift;
    if (mode == RICE_LEFT) return l;
    const int u = pixel[-width] >> shift, ul = pixel[-width-1] >> shift;
    if (ul >= l && ul >= u) return l < u ? l : u;
    if (ul <= l && ul <= u) return l > u ? l : u;
    return l + u - ul;
}

static inline unsigned gcf1_residual(const uint8_t *pixel, int x, int y, int width,
                                     unsigned predictor, unsigned shift)
{
    const unsigned q = *pixel >> shift;
    if (predictor == RICE_NONE) return q;
    const unsigned mod = 256u >> shift;
    const unsigned r = (q - predict(pixel, x, y, width, predictor, shift)) & (mod - 1);
    return r < mod / 2 ? 2 * r : 2 * (mod - r) - 1;
}

typedef struct {
    uint8_t *next;
    unsigned bits;
    uint32_t word;
} writer_t;

// Calls append at most 24 bits. The caller reserves the exact block size first.
static inline void put(writer_t *w, unsigned n, unsigned value)
{
    w->word = (w->word << n) | value;
    w->bits += n;
    while (w->bits >= 8) {
        w->bits -= 8;
        *w->next++ = w->word >> w->bits;
    }
}

static inline size_t gcf1_write_header(uint8_t *dst, uint16_t width, uint16_t height,
                                       unsigned codec, unsigned predictor, unsigned shift,
                                       unsigned window_bits, size_t payload_bytes)
{
    memcpy(dst, "GCF1", 4);
    dst[4] = codec;
    dst[5] = predictor;
    dst[6] = shift;
    dst[7] = window_bits;
    dst[8] = width;
    dst[9] = width >> 8;
    dst[10] = height;
    dst[11] = height >> 8;
    for (int i = 0; i < 4; i++) dst[12+i] = payload_bytes >> (8*i);
    return RICE_HEADER_SIZE + payload_bytes;
}
