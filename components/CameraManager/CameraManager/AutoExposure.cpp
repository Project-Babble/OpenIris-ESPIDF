#include "AutoExposure.hpp"

#include <rom/tjpgd.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace AutoExposure
{
static const char* TAG = "[AUTO_EXPOSURE]";

static constexpr size_t MAX_JPEG_BYTES = 32 * 1024;
static constexpr size_t MAX_SAMPLES = 64 * 64;  // up to 512x512 source at 1/8 scale
static constexpr int MANUAL_EXPOSURE = 300;
static constexpr int MANUAL_GAIN = 2;

static Params s_params;
static volatile bool s_enabled = false;
static TaskHandle_t s_task = nullptr;
static SemaphoreHandle_t s_sensorMutex = nullptr;
static uint8_t* s_jpeg = nullptr;
static size_t s_jpegLen = 0;
static volatile bool s_busy = false;  // set while the task owns s_jpeg
static uint32_t s_frameCounter = 0;
static uint32_t s_ignoreUntilFrame = 0;  // frames before this are still showing the previous exposure
static uint32_t s_totalFrames = 0;
static uint32_t s_oversizeDrops = 0;
static size_t s_maxLen = 0;
static int s_vts = 0;
static Metrics s_metrics;
static uint32_t s_decCount = 0;
static uint32_t s_decSumUs = 0;
static uint32_t s_decMaxUs = 0;
static uint32_t s_writeMaxUs = 0;
static uint32_t s_lastQueryFrames = 0;
static int64_t s_lastQueryUs = 0;
static int s_manualGain = MANUAL_GAIN;
static State s_state = {MANUAL_EXPOSURE, MANUAL_GAIN};

// ---------------------------------------------------------------- controller
// weight of a sample at normalised position (-1..1) on one axis: 1 inside the flat centre, ramping to edge_weight at the border
static float axisWeight(const Params& p, const float n)
{
    const float a = std::fabs(n);
    if (a <= p.center_flat)
        return 1.0f;
    const float t = (a - p.center_flat) / std::max(1.0f - p.center_flat, 0.01f);
    return 1.0f + (p.edge_weight - 1.0f) * std::min(t, 1.0f);
}

State step(const Params& p, State in, const uint8_t* luma, const size_t count, const size_t width, bool* changed, Metrics* metrics)
{
    if (changed)
        *changed = false;
    if (!luma || count == 0 || width == 0)
        return in;

    // center weighted histogram: the face sits in the middle and is IR lit, dark or clipped edges are fine
    const size_t rows = count / width;
    float hist[256] = {};
    float total = 0.0f;
    for (size_t y = 0; y < rows; y++)
    {
        const float wy = axisWeight(p, (y + 0.5f) / rows * 2.0f - 1.0f);
        for (size_t x = 0; x < width; x++)
        {
            const float w = wy * axisWeight(p, (x + 0.5f) / width * 2.0f - 1.0f);
            hist[luma[y * width + x]] += w;
            total += w;
        }
    }
    if (total <= 0.0f)
        return in;

    float clipped = 0.0f;
    for (int v = 240; v < 256; v++)
        clipped += hist[v];
    const float clippedFrac = clipped / total;

    // robust mean: clipped pixels carry no brightness information (a bright IR reflection says nothing about
    // how dark the rest of the scene is), so leave them out, and also drop the brightest glint_trim fraction
    const float keep = std::max(1e-3f, (total - clipped) * (1.0f - p.glint_trim));
    float taken = 0.0f;
    float sum = 0.0f;
    for (int v = 0; v < 240 && taken < keep; v++)
    {
        const float n = std::min(hist[v], keep - taken);
        sum += n * v;
        taken += n;
    }
    const float mean = std::max(1.0f, taken > 0.0f ? sum / taken : 1.0f);

    // background edges: mean of each of the four edge strips, then the three darkest averaged. The face usually
    // reaches one edge (chin / forehead), that edge is allowed to be bright.
    float edgeMean = 0.0f;
    {
        const size_t th = std::max<size_t>(1, static_cast<size_t>(std::lround(rows * p.edge_frac)));
        const size_t tw = std::max<size_t>(1, static_cast<size_t>(std::lround(width * p.edge_frac)));
        float sums[4] = {0, 0, 0, 0};
        float cnts[4] = {0, 0, 0, 0};
        for (size_t y = 0; y < rows; y++)
        {
            for (size_t x = 0; x < width; x++)
            {
                const float v = luma[y * width + x];
                if (y < th) { sums[0] += v; cnts[0]++; }
                if (y >= rows - th) { sums[1] += v; cnts[1]++; }
                if (x < tw) { sums[2] += v; cnts[2]++; }
                if (x >= width - tw) { sums[3] += v; cnts[3]++; }
            }
        }
        float m[4];
        for (int i = 0; i < 4; i++)
            m[i] = cnts[i] > 0 ? sums[i] / cnts[i] : 255.0f;
        std::sort(m, m + 4);
        edgeMean = (m[0] + m[1] + m[2]) / 3.0f;
    }
    if (metrics)
    {
        metrics->center = mean;
        metrics->edge = edgeMean;
    }

    float ratio = p.target / mean;
    // background suppression: darken while the dark edges are above the ceiling, but never push the face
    // below center_min. Near the ceiling just stop brightening (hysteresis) so the two goals don't fight.
    if (edgeMean > p.edge_ceiling)
    {
        const float edgeRatio = p.edge_ceiling / std::max(edgeMean, 1.0f);
        const float floorRatio = p.center_min / mean;
        ratio = std::min(ratio, std::max(edgeRatio, floorRatio));
    }
    else if (edgeMean > 0.8f * p.edge_ceiling && mean >= p.center_min)
    {
        ratio = std::min(ratio, 1.0f);
    }
    // clipping only ever limits the controller, it must not fight the mean (that causes pumping):
    //  - heavy clipping: back off
    //  - moderate clipping: hold, never brighten further
    if (clippedFrac > p.max_clipped)
        ratio = std::min(ratio, 0.85f);
    else if (clippedFrac > p.hold_clipped)
        ratio = std::min(ratio, 1.0f);

    if (std::fabs(ratio - 1.0f) < p.deadband)
        return in;

    // damped, bounded correction
    const float corr = std::clamp(std::pow(ratio, p.damping), p.max_step_down, p.max_step_up);

    State out = in;
    if (corr > 1.0f)
    {
        // brighter: exposure first, gain only once exposure is maxed
        if (out.exposure < p.exposure_max)
        {
            int e = static_cast<int>(std::lround(out.exposure * corr));
            if (e == out.exposure)
                e++;
            out.exposure = std::min(e, p.exposure_max);
        }
        else
        {
            const int dg = p.gain_linear ? std::max(1, static_cast<int>(std::lround(std::max(out.gain, 1) * corr)) - std::max(out.gain, 1))
                                         : std::max(1, static_cast<int>(std::lround(std::log2(corr) * 8)));
            out.gain = std::min(out.gain + dg, p.gain_max);
        }
    }
    else
    {
        // darker: shed gain first (noise), then exposure
        if (out.gain > p.gain_min)
        {
            const int dg = p.gain_linear ? std::max(1, std::max(out.gain, 1) - static_cast<int>(std::lround(std::max(out.gain, 1) * corr)))
                                         : std::max(1, static_cast<int>(std::lround(-std::log2(corr) * 8)));
            out.gain = std::max(out.gain - dg, p.gain_min);
        }
        else
        {
            int e = static_cast<int>(std::lround(out.exposure * corr));
            if (e == out.exposure)
                e--;
            out.exposure = std::max(e, p.exposure_min);
        }
    }

    if (changed)
        *changed = (out.exposure != in.exposure || out.gain != in.gain);
    return out;
}

// ---------------------------------------------------------------- metering
struct DecodeCtx
{
    const uint8_t* data;
    size_t len;
    size_t pos;
    uint8_t* luma;
    size_t lumaCount;
    size_t width;  // output width in pixels
};

static UINT jpegIn(JDEC* jd, BYTE* buf, UINT n)
{
    auto* c = static_cast<DecodeCtx*>(jd->device);
    const size_t left = c->len - c->pos;
    const UINT take = static_cast<UINT>(std::min<size_t>(n, left));
    if (buf)
        memcpy(buf, c->data + c->pos, take);
    c->pos += take;
    return take;
}

static UINT jpegOut(JDEC* jd, void* bitmap, JRECT* rect)
{
    auto* c = static_cast<DecodeCtx*>(jd->device);
    const auto* px = static_cast<const uint8_t*>(bitmap);  // RGB888
    const int w = rect->right - rect->left + 1;
    const int h = rect->bottom - rect->top + 1;
    for (int y = 0; y < h; y++)
    {
        for (int x = 0; x < w; x++)
        {
            const size_t idx = static_cast<size_t>(rect->top + y) * c->width + (rect->left + x);
            if (idx >= c->lumaCount)
                return 1;
            const uint8_t* p = px + (y * w + x) * 3;
            c->luma[idx] = static_cast<uint8_t>((p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8);
        }
    }
    return 1;
}

// returns number of luma samples, 0 on failure
static size_t decodeLuma(const uint8_t* jpeg, size_t len, uint8_t* luma, size_t* widthOut)
{
    static uint8_t work[3500];  // tjpgd work area; only used from the AE task
    DecodeCtx ctx = {jpeg, len, 0, luma, MAX_SAMPLES, 0};
    JDEC jd;
    if (jd_prepare(&jd, jpegIn, work, sizeof(work), &ctx) != JDR_OK)
        return 0;
    constexpr int scale = 3;  // 1/8: DC-only, one pixel per 8x8 block
    ctx.width = (jd.width + 7) >> scale;
    const size_t rows = (jd.height + 7) >> scale;
    if (ctx.width * rows > MAX_SAMPLES)
        return 0;
    if (jd_decomp(&jd, jpegOut, scale) != JDR_OK)
        return 0;
    *widthOut = ctx.width;
    return ctx.width * rows;
}

// ---------------------------------------------------------------- sensor
static void ensureMutex()
{
    if (!s_sensorMutex)
        s_sensorMutex = xSemaphoreCreateMutex();
}

static void writeGain(sensor_t* s, const int gain)
{
    if (s_params.gain_fine)
    {
        // OV3660 gain is a 6.4 fixed point value in 0x350a/0x350b, whole-number agc_gain steps are far too coarse
        const int v = gain > 0 ? gain - 1 : 0;
        s->set_reg(s, 0x350a, 0xff, (v >> 8) & 0x03);
        s->set_reg(s, 0x350b, 0xff, v & 0xff);
    }
    else
    {
        s->set_agc_gain(s, gain);
    }
}

static void writeSensor(sensor_t* s, const State& prev, const State& st)
{
    xSemaphoreTake(s_sensorMutex, portMAX_DELAY);
    if (s_params.gain_fine)
    {
        // OV3660: every I2C transaction costs ~0.6ms, so only touch what changed and write registers directly
        if (st.exposure != prev.exposure)
        {
            const int e = st.exposure;
            if ((e >> 12) != (prev.exposure >> 12))
                s->set_reg(s, 0x3500, 0xff, (e >> 12) & 0x0f);
            s->set_reg(s, 0x3501, 0xff, (e >> 4) & 0xff);
            s->set_reg(s, 0x3502, 0xff, (e << 4) & 0xf0);
        }
        if (st.gain != prev.gain)
            writeGain(s, st.gain);
        // the sensor can silently turn its own AEC/AGC back on (e.g. after a framesize change), keep it off:
        // 0x3503 bit0 = manual AEC, bit1 = manual AGC
        const int mode = s->get_reg(s, 0x3503, 0xff);
        if (mode >= 0 && (mode & 0x03) != 0x03)
        {
            ESP_LOGW(TAG, "sensor re-enabled its own AEC/AGC (0x3503=0x%02x), forcing manual", mode);
            s->set_reg(s, 0x3503, 0xff, mode | 0x03);
            s->set_aec_value(s, st.exposure);
            writeGain(s, st.gain);
        }
    }
    else
    {
        s->set_exposure_ctrl(s, 0);
        s->set_gain_ctrl(s, 0);
        s->set_aec_value(s, st.exposure);
        writeGain(s, st.gain);
    }
    xSemaphoreGive(s_sensorMutex);
}

static void configureForSensor(sensor_t* s);

void applyManual(sensor_t* s)
{
    if (!s)
        return;
    ensureMutex();
    configureForSensor(s);
    xSemaphoreTake(s_sensorMutex, portMAX_DELAY);
    s->set_exposure_ctrl(s, 0);
    s->set_aec2(s, 0);
    s->set_gain_ctrl(s, 0);
    s->set_aec_value(s, MANUAL_EXPOSURE);
    writeGain(s, s_manualGain);
    xSemaphoreGive(s_sensorMutex);
    s_state = {MANUAL_EXPOSURE, s_manualGain};
}

static void aeTask(void*)
{
    uint8_t* luma = static_cast<uint8_t*>(malloc(MAX_SAMPLES));
    while (true)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (s_enabled && luma && s_jpegLen)
        {
            if (sensor_t* sensor = esp_camera_sensor_get())
            {
                size_t width = 0;
                const int64_t t0 = esp_timer_get_time();
                const size_t n = decodeLuma(s_jpeg, s_jpegLen, luma, &width);
                const uint32_t dt = static_cast<uint32_t>(esp_timer_get_time() - t0);
                s_decCount++;
                s_decSumUs += dt;
                s_decMaxUs = std::max(s_decMaxUs, dt);
                if (n)
                {
                    bool changed = false;
                    const State next = step(s_params, s_state, luma, n, width, &changed, &s_metrics);
                    if (changed)
                    {
                        ESP_LOGD(TAG, "exposure %d->%d gain %d->%d", s_state.exposure, next.exposure, s_state.gain, next.gain);
                        const State prev = s_state;
                        s_state = next;
                        const int64_t w0 = esp_timer_get_time();
                        writeSensor(sensor, prev, s_state);
                        s_writeMaxUs = std::max(s_writeMaxUs, static_cast<uint32_t>(esp_timer_get_time() - w0));
                        s_ignoreUntilFrame = s_frameCounter + s_params.settle_frames;
                    }
                }
            }
        }
        s_busy = false;
    }
}

void begin()
{
    if (s_task)
        return;
    ensureMutex();
    s_jpeg = static_cast<uint8_t*>(heap_caps_malloc(MAX_JPEG_BYTES, MALLOC_CAP_8BIT));
    if (!s_jpeg)
    {
        ESP_LOGE(TAG, "No memory for metering buffer, auto exposure unavailable");
        return;
    }
    xTaskCreate(aeTask, "auto_exposure", 6144, nullptr, 2, &s_task);
}

// sensor specific limits: units of exposure/gain differ between OV2640 and OV3660
static void configureForSensor(sensor_t* s)
{
    if (s->id.PID == OV3660_PID)
    {
        s_params.gain_linear = true;
        s_params.gain_fine = true;  // gain in 1/16x units: 16 = 1x
        s_params.gain_min = 16;
        s_params.gain_max = 16 * 16;  // 16x, above this the noise costs more than the brightness helps
        s_manualGain = 2 * 16;
        // aec_value is in sensor lines, max = frame length (VTS). Cap at half of it:
        // short exposures limit motion blur and can never stretch the frame time.
        const int vts = (s->get_reg(s, 0x380e, 0xff) << 8) | s->get_reg(s, 0x380f, 0xff);
        s_vts = vts;
        if (vts > 16)
            s_params.exposure_max = std::min(s_params.exposure_max, vts / 2);
        ESP_LOGI(TAG, "OV3660: VTS=%d, exposure range %d..%d, gain %d..%d (1/16x)", vts, s_params.exposure_min, s_params.exposure_max,
                 s_params.gain_min, s_params.gain_max);
    }
}

void setEnabled(const bool enabled)
{
    if (enabled && !s_task)
        begin();
    if (enabled && !s_enabled)
    {
        // start from the current manual values; sensor's own AEC/AGC must be off
        if (sensor_t* s = esp_camera_sensor_get())
            applyManual(s);
    }
    s_enabled = enabled && s_task;
}

bool isEnabled()
{
    return s_enabled;
}

void noteOversizeDrop()
{
    s_oversizeDrops++;
}

void statusString(char* out, const size_t outSize)
{
    const int64_t now = esp_timer_get_time();
    const uint32_t frames = s_totalFrames - s_lastQueryFrames;
    const float secs = s_lastQueryUs ? (now - s_lastQueryUs) / 1e6f : 0.0f;
    const int fps10 = secs > 0.1f ? static_cast<int>(frames / secs * 10.0f) : 0;  // fps x10
    // c/b: center and darkest-edge brightness the controller sees, e/g: exposure and gain against their caps,
    // dec: average/max JPEG decode time, wr: slowest sensor write. Keep it short, the CDC reply path truncates.
    snprintf(out, outSize, "en=%d c=%d b=%d e=%d/%d g=%d fps=%d.%d max=%u drop=%u dec=%u/%uus wr=%uus", s_enabled ? 1 : 0, (int)s_metrics.center,
             (int)s_metrics.edge, s_state.exposure, s_params.exposure_max, s_state.gain, fps10 / 10, fps10 % 10, (unsigned)s_maxLen,
             (unsigned)s_oversizeDrops, (unsigned)(s_decCount ? s_decSumUs / s_decCount : 0), (unsigned)s_decMaxUs, (unsigned)s_writeMaxUs);
    s_decCount = s_decSumUs = s_decMaxUs = s_writeMaxUs = 0;
    s_lastQueryFrames = s_totalFrames;
    s_lastQueryUs = now;
    s_maxLen = 0;
}

static bool sampleDue()
{
    if (!s_enabled || s_busy)
        return false;
    return !(++s_frameCounter < s_ignoreUntilFrame || s_frameCounter % s_params.sample_every_n != 0);
}

void submitFrame(const uint8_t* jpeg, const size_t len)
{
    s_totalFrames++;
    if (len > s_maxLen)
        s_maxLen = len;
    if (!jpeg || len == 0 || len > MAX_JPEG_BYTES || !sampleDue())
        return;
    s_busy = true;
    memcpy(s_jpeg, jpeg, len);
    s_jpegLen = len;
    xTaskNotifyGive(s_task);
}

}  // namespace AutoExposure
