// GCF1 Rice encoder for tightly packed, row-major 8-bit grayscale images.
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RICE_NONE = 0, RICE_LEFT = 1, RICE_ABOVE = 2, RICE_MED = 3
} rice_predictor_t;

typedef struct {
    uint16_t width, height;
    rice_predictor_t predictor;
    uint8_t shift;  // 0 lossless, 1 drops one bit, 2 drops two bits.
} rice_params_t;

enum { RICE_HEADER_SIZE = 16 };

// Worst-case complete frame size for any supported shift. Returns zero for
// empty images or images over 1,048,576 pixels.
size_t rice_bound(uint16_t width, uint16_t height);

// Encode one complete frame. Returns bytes written, or zero on invalid input
// or insufficient capacity. Source and destination must not overlap.
// On failure discard any partial output. No heap or scratch buffer is used.
size_t rice_encode(const rice_params_t *p, const uint8_t *src, size_t src_len,
                   uint8_t *dst, size_t cap);

// Optional row-band interface. Reserve rows * rice_row_bound(width) bytes
// for each band. src points at the first pixel of first_row, with at least
// rows * width readable bytes. If first_row > 0, the preceding row must
// also be contiguous and readable. Returns payload bytes, or zero on failure.
size_t rice_row_bound(uint16_t width);
size_t rice_encode_rows(const rice_params_t *p, const uint8_t *src,
                        unsigned first_row, unsigned rows, uint8_t *dst, size_t cap);

// Concatenate band payloads in row order at dst + RICE_HEADER_SIZE, then
// write the frame header. Returns total bytes, or zero on invalid arguments.
size_t rice_finish_frame(const rice_params_t *p, uint8_t *dst, size_t cap, size_t payload_bytes);

#ifdef __cplusplus
}
#endif
