# Rice encoder for ESP-IDF

Encodes a tightly packed GRAY8 image into one self-contained GCF1 Rice frame.
The XIAO camera profile uses a median edge detector (`RICE_MED`) and drops one
low bit (`shift = 1`). The existing GCF1 viewer decodes these frames.

## Import

Extract the package into your ESP-IDF project's `components/` directory so
that `components/rice_encoder/CMakeLists.txt` exists. Add
`PRIV_REQUIRES rice_encoder` to the `idf_component_register(...)` call of
the component that calls the encoder. Use `REQUIRES rice_encoder` if one of
its public headers includes `rice_encoder.h`. Build the project with
`idf.py build` for the `esp32s3` target.

## Encode a frame

```c
#include "rice_encoder.h"

static const rice_params_t camera = {
    .width = 300, .height = 300, .predictor = RICE_MED, .shift = 1
};

size_t encode_camera_frame(const uint8_t *gray, size_t gray_len,
                           uint8_t *out, size_t out_cap)
{
    return rice_encode(&camera, gray, gray_len, out, out_cap);
}
```

Allocate `rice_bound(width, height)` bytes once for the output and reuse that
buffer after its consumer finishes. At 300 × 300 this is **93,016 bytes**.
The input is 90,000 contiguous grayscale bytes for that size, one byte per
pixel with no row padding. The caller owns both buffers, which must be
separate. The return value is the exact byte count to transmit or save.
Zero indicates failure and any partial output should be discarded.

The encoder uses no heap, creates no tasks, and runs synchronously on the
calling task's core. On the camera the caller is pinned to core 1. Separate
calls can run concurrently with separate outputs. For multi-core encoding of
one image, the header documents how to encode disjoint row bands and assemble
their payloads in order.

| Shift | Decoded 8-bit value for input Y | Maximum absolute error |
| --- | --- | --- |
| 0 | Y | 0 |
| 1 | 2 × floor(Y / 2) | 1 |
| 2 | 4 × floor(Y / 4) + 2 | 2 |

Width and height must each fit in 16 bits, with 1 to 1,048,576 pixels per frame.
The 16-byte little-endian GCF1 header includes the predictor, shift, dimensions
and payload size. The encoder accepts internal RAM or PSRAM buffers. Camera
capture and transport are supplied by the calling project.
