#include "rice_encoder.h"
#include "private/gcf1_internal.h"
#include <stdbool.h>

enum { BLOCK = 32, RAW = 255 };

size_t rice_row_bound(uint16_t width)
{
    return width + (width + BLOCK - 1) / BLOCK;
}

size_t rice_bound(uint16_t width, uint16_t height)
{
    size_t pixels = (size_t)width * height;
    if (!pixels || pixels > 1024 * 1024) return 0;
    return RICE_HEADER_SIZE + height * rice_row_bound(width);
}

static bool valid(const rice_params_t *p)
{
    return p && p->shift <= 2 && (unsigned)p->predictor <= RICE_MED &&
           rice_bound(p->width, p->height) != 0;
}

// Sum four byte quotients at once in two independent 16-bit lanes.
static unsigned rice_cost(const uint8_t *v, unsigned n, unsigned k)
{
    const uint32_t mask = (255u >> k) * 0x01010101u;
    uint32_t lanes = 0;
    unsigned i = 0;
    for (; i + 4 <= n; i += 4) {
        uint32_t four;
        memcpy(&four, v + i, sizeof four);
        four = (four >> k) & mask;
        lanes += (four & 0x00ff00ffu) + ((four >> 8) & 0x00ff00ffu);
    }
    unsigned cost = n * (1 + k) + (lanes >> 16) + (lanes & 65535);
    for (; i < n; i++) cost += v[i] >> k;
    return cost;
}

// Carry left and upper-left in registers. Each iteration loads just the new
// sample and the one above it from the PSRAM-backed camera image.
static inline unsigned rice_med_values(const uint8_t *src, int width, int x,
                                       unsigned shift, uint8_t *values, unsigned n)
{
    const uint8_t *above = src - width;
    const unsigned mask = 255u >> shift;
    const unsigned sign_bit = 7 - shift;
    int ul = (x ? above[-1] : above[0]) >> shift;
    int left = x ? src[-1] >> shift : ul;
    unsigned sum = 0;
    for (unsigned i = 0; i < n; i++) {
        int up = above[i] >> shift, pixel = src[i] >> shift;
        int lo = left < up ? left : up, hi = left > up ? left : up;
        int gradient = left + up - ul;
        int pred = gradient < lo ? lo : gradient > hi ? hi : gradient;
        unsigned r = (unsigned)(pixel - pred) & mask;
        values[i] = ((r << 1) ^ (0u - (r >> sign_bit))) & mask;
        sum += values[i];
        left = pixel;
        ul = up;
    }
    return sum;
}

static unsigned rice_values(const rice_params_t *p, const uint8_t *src, int x, int y,
                            uint8_t *values, unsigned n)
{
    if (p->predictor == RICE_MED && y) {
        // Constant shifts let the S3 specialize the inner loops for live Rice.
        if (!p->shift) return rice_med_values(src, p->width, x, 0, values, n);
        if (p->shift == 1) return rice_med_values(src, p->width, x, 1, values, n);
    }
    unsigned sum = 0;
    for (unsigned i = 0; i < n; i++) {
        values[i] = gcf1_residual(src + i, x + i, y, p->width, p->predictor, p->shift);
        sum += values[i];
    }
    return sum;
}

static size_t encode_rice_block(const rice_params_t *p, const uint8_t *src, int x, int y,
                                unsigned n, uint8_t *dst, size_t cap)
{
    _Alignas(4) uint8_t values[BLOCK];
    unsigned sum = rice_values(p, src, x, y, values, n);
    // Increasing k saves floor((v + 2^k) / 2^(k+1)) quotient bits per sample
    // at the cost of one remainder bit. If sum >= 3*n*2^k, savings exceed n.
    unsigned k = 0;
    while (sum >= ((3 * n) << k)) k++;
    unsigned bits = k ? rice_cost(values, n, k) : n + sum;
    while (k < 7) {
        unsigned next = rice_cost(values, n, k + 1);
        if (next >= bits) break;
        bits = next;
        k++;
    }
    const unsigned depth = 8 - p->shift;
    unsigned bytes = (bits + 7) / 8;
    const unsigned raw_bytes = (n * depth + 7) / 8;
    if (bytes >= raw_bytes) {
        if (cap < 1 + raw_bytes) return 0;
        dst[0] = RAW;
        if (depth == 8) memcpy(dst + 1, src, n);
        else {
            writer_t w = {.next = dst + 1};
            for (unsigned i = 0; i < n; i++) put(&w, depth, src[i] >> p->shift);
            if (w.bits) put(&w, 8 - w.bits, 0);
        }
        return 1 + raw_bytes;
    }
    if (cap < 1 + bytes) return 0;
    dst[0] = k;
    writer_t w = {.next = dst + 1};
    unsigned one = 1u << k;
    for (unsigned i = 0; i < n; i++) {
        unsigned v = values[i], length = (v >> k) + 1 + k;
        // w.bits < 8. A single reservoir append handles common codes.
        while (length > 24) {
            put(&w, 16, 0);
            length -= 16;
        }
        put(&w, length, one | (v & (one - 1)));
    }
    if (w.bits) put(&w, 8 - w.bits, 0);
    return 1 + bytes;
}

size_t rice_encode_rows(const rice_params_t *p, const uint8_t *src,
                        unsigned first_row, unsigned rows, uint8_t *dst, size_t cap)
{
    if (!valid(p) || !src || !dst || first_row >= p->height ||
        !rows || rows > p->height - first_row) return 0;
    size_t pos = 0;
    for (unsigned y = first_row; y < first_row + rows; y++) {
        for (int x = 0; x < p->width; x += BLOCK) {
            unsigned n = p->width - x < BLOCK ? p->width - x : BLOCK;
            size_t bytes = encode_rice_block(p, src, x, y, n, dst + pos, cap - pos);
            if (!bytes) return 0;
            src += n;
            pos += bytes;
        }
    }
    return pos;
}

size_t rice_finish_frame(const rice_params_t *p, uint8_t *dst, size_t cap, size_t payload_bytes)
{
    if (!valid(p) || !dst || cap < RICE_HEADER_SIZE || !payload_bytes ||
        payload_bytes > cap - RICE_HEADER_SIZE ||
        payload_bytes > rice_bound(p->width, p->height) - RICE_HEADER_SIZE) return 0;
    return gcf1_write_header(dst, p->width, p->height, 2, p->predictor, p->shift, 0, payload_bytes);
}

size_t rice_encode(const rice_params_t *p, const uint8_t *src, size_t src_len,
                   uint8_t *dst, size_t cap)
{
    if (!valid(p) || !src || src_len < (size_t)p->width * p->height ||
        !dst || cap <= RICE_HEADER_SIZE) return 0;
    size_t bytes = rice_encode_rows(p, src, 0, p->height, dst + RICE_HEADER_SIZE, cap - RICE_HEADER_SIZE);
    return rice_finish_frame(p, dst, cap, bytes);
}
