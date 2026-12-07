// Host-side GCF1 Rice decoder used by tools/viewer/rice_decoder.py via ctypes.
// Mirrors components/rice_encoder and reuses its predictor so both sides agree.
#include "private/gcf1_internal.h"

#if defined(_WIN32)
#define GRAY_API __declspec(dllexport)
#else
#define GRAY_API __attribute__((visibility("default")))
#endif

// Layout must match rice_decoder.Params.
typedef struct {
    uint16_t width, height;
    int codec, predictor;
    uint8_t shift, window_bits;
} gray_params_t;

enum { BLOCK = 32, RAW = 255, CODEC_RICE = 2 };

typedef struct {
    const uint8_t *data;
    size_t bit, end_bit;
} reader_t;

static int read_bits(reader_t *r, unsigned n, unsigned *out)
{
    if (r->end_bit - r->bit < n) return 0;
    unsigned v = 0;
    while (n--) {
        v = (v << 1) | ((r->data[r->bit >> 3] >> (7 - (r->bit & 7))) & 1);
        r->bit++;
    }
    *out = v;
    return 1;
}

// Returns 1 on success, 0 on a malformed or truncated frame.
GRAY_API int gray_decode(const gray_params_t *p, const uint8_t *frame, size_t frame_len,
                         uint8_t *out, size_t out_cap)
{
    if (!p || !frame || !out || p->codec != CODEC_RICE || p->predictor > RICE_MED ||
        p->shift > 2 || p->window_bits || frame_len < RICE_HEADER_SIZE) return 0;
    const unsigned w = p->width, h = p->height, shift = p->shift;
    const size_t pixels = (size_t)w * h;
    if (!pixels || pixels > 1024 * 1024 || out_cap < pixels) return 0;

    const unsigned mod = 256u >> shift, depth = 8 - shift;
    // Shift 2 reconstructs to the middle of each 4-level bucket (see encoder README).
    const unsigned bias = shift == 2 ? 2 : 0;
    reader_t r = {.data = frame, .bit = RICE_HEADER_SIZE * 8, .end_bit = frame_len * 8};

    for (unsigned y = 0; y < h; y++) {
        for (unsigned x0 = 0; x0 < w; x0 += BLOCK) {
            const unsigned n = w - x0 < BLOCK ? w - x0 : BLOCK;
            unsigned k;
            if (!read_bits(&r, 8, &k) || (k > 7 && k != RAW)) return 0;
            for (unsigned i = 0; i < n; i++) {
                const unsigned x = x0 + i;
                uint8_t *px = out + (size_t)y * w + x;
                unsigned q;
                if (k == RAW) {
                    if (!read_bits(&r, depth, &q)) return 0;
                } else {
                    unsigned zeros = 0, bit, rem;
                    for (;;) {
                        if (!read_bits(&r, 1, &bit)) return 0;
                        if (bit) break;
                        if (++zeros > (255u >> k)) return 0;
                    }
                    if (!read_bits(&r, k, &rem)) return 0;
                    const unsigned v = (zeros << k) | rem;
                    if (v >= mod) return 0;
                    const unsigned res = (v & 1) ? mod - (v + 1) / 2 : v / 2;
                    q = p->predictor == RICE_NONE
                            ? v
                            : (predict(px, x, y, w, p->predictor, shift) + res) & (mod - 1);
                }
                *px = (uint8_t)((q << shift) | bias);
            }
            r.bit = (r.bit + 7) & ~(size_t)7;  // blocks are byte aligned
        }
    }
    return r.bit == r.end_bit;  // payload must be consumed exactly
}
