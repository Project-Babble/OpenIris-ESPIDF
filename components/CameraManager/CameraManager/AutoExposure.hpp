#pragma once
#ifndef AUTOEXPOSURE_HPP
#define AUTOEXPOSURE_HPP

#include <cstddef>
#include <cstdint>

#include "esp_camera.h"

// Software auto exposure for eye/face tracking.
//
// The sensor's built-in AEC/AGC averages the whole frame, which IR glints, the LED
// and dark backgrounds throw off. Instead we meter the JPEG stream ourselves:
//   1. every Nth frame is copied into a side buffer (cheap, done on the caller's task)
//   2. a low priority task decodes it with the ROM JPEG decoder at 1/8 scale (30x30 for 240x240)
//   3. a center weighted, robust brightness (mean ignoring clipped pixels and the brightest few percent),
//      the brightness of the darkest frame edges and the clipped fraction drive a damped log-domain
//      controller that sets the sensor's manual exposure/gain.
namespace AutoExposure
{

struct Params
{
    float target = 110.0f;       // desired robust mean luma (0-255)
    float deadband = 0.12f;      // ignore errors smaller than +-12% to avoid hunting
    float damping = 0.5f;        // 0-1, exponent applied to the correction ratio
    float max_step_up = 1.4f;    // largest brighten / darken change applied per update
    float max_step_down = 0.7f;
    float center_min = 70.0f;    // the face (center) is never allowed to go darker than this while we darken the background
    float edge_ceiling = 30.0f;  // want the dark background edges at or below this brightness
    float edge_frac = 0.15f;     // thickness of the edge strips, as a fraction of the frame
    float center_flat = 0.5f;    // central fraction of the frame (per axis) that counts fully; weight falls off outside it
    float edge_weight = 0.05f;   // weight at the very edge, the face is in the middle so edges barely matter
    float glint_trim = 0.02f;    // top fraction of pixels ignored when computing the mean
    float hold_clipped = 0.05f;  // clipped (>=240) fraction above which we stop brightening
    float max_clipped = 0.25f;   // clipped fraction above which we force darker
    int exposure_min = 1;        // sensor aec_value units
    int exposure_max = 600;      // kept below the frame time so we don't lose fps
    int gain_min = 0;            // sensor agc_gain units
    int gain_max = 30;
    bool gain_fine = false;      // write the sensor gain register directly in 1/16x units (OV3660) instead of whole-number agc_gain
    bool gain_linear = false;    // true if agc_gain is a plain multiplier (OV3660), false for log-ish register (OV2640)
    int sample_every_n = 6;      // meter every Nth frame (decoding costs CPU, a slow loop does not need more)
    int settle_frames = 8;       // frames ignored after a change (sensor + frame buffer latency)
};

// What the last step measured (for diagnostics).
struct Metrics
{
    float center = 0;  // robust center brightness
    float edge = 0;    // mean of the three darkest edge strips
};

struct State
{
    int exposure;
    int gain;
};

// Pure controller step, no hardware access (unit testable).
// luma: 8-bit samples laid out row by row, `width` samples per row (metering is center weighted).
// Returns the new state, `changed` is set when it differs from `in`.
State step(const Params& p, State in, const uint8_t* luma, size_t count, size_t width, bool* changed = nullptr, Metrics* metrics = nullptr);

// Start the metering task (idempotent). Takes the sensor lazily from esp_camera.
void begin();
void setEnabled(bool enabled);
bool isEnabled();
// Switch to fixed manual exposure/gain (used when disabled) and make sure the sensor's own AEC/AGC are off.
void applyManual(sensor_t* sensor);
// Call for every JPEG frame about to be sent; very cheap unless this frame is sampled.
void submitFrame(const uint8_t* jpeg, size_t len);
// Count a frame that had to be dropped because it didn't fit the transfer buffer.
void noteOversizeDrop();
// Short one-line status for diagnostics, resets the per-interval counters (fps, max frame size).
void statusString(char* out, size_t outSize);

}  // namespace AutoExposure

#endif
