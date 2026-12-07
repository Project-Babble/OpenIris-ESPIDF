#include "UVCStream.hpp"

#ifdef CONFIG_GENERAL_INCLUDE_UVC_MODE
#include <cstdio>  // for snprintf
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if CONFIG_UVC_RICE_ENCODER
#include <atomic>
#include "esp_heap_caps.h"
#include "freertos/semphr.h"
#include "rice_encoder.h"
#endif

static const char* UVC_STREAM_TAG = "[UVC DEVICE]";

#if CONFIG_UVC_RICE_ENCODER
// GCF1 Rice pipeline. Core 1 runs only the encoder: it captures grayscale
// frames and encodes each one whole into one of three output slots. The UVC
// task on core 0 sends the newest finished slot, so encoding the next frame
// overlaps with the USB transfer of the previous one.
namespace RicePipeline
{
constexpr int NUM_SLOTS = 3;
constexpr int ENCODER_CORE = 1;
constexpr UBaseType_t ENCODER_PRIORITY = 5;

struct slot_t
{
    uint8_t* buf;
    size_t len;
    uint16_t width, height;
    struct timeval timestamp;
};

static slot_t s_slots[NUM_SLOTS];
static size_t s_slot_cap;
// Slot ownership, guarded by s_lock: the encoder writes s_writing, s_latest is
// the newest finished frame (-1 once taken) and s_sending is being copied out
// by the UVC task.
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static int s_writing = -1, s_latest = -1, s_sending = -1;
static SemaphoreHandle_t s_new_frame;
static TaskHandle_t s_task;
static std::atomic<bool> s_streaming{false};
static uvc_fb_t s_fb;

static bool active()
{
    return s_task != nullptr;
}

static int claim_free_slot()
{
    taskENTER_CRITICAL(&s_lock);
    int idx = 0;
    while (idx == s_latest || idx == s_sending)
    {
        idx++;
    }
    s_writing = idx;
    taskEXIT_CRITICAL(&s_lock);
    return idx;
}

static void encoder_task(void*)
{
    bool warned = false;
    for (;;)
    {
        if (!s_streaming.load())
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // woken by the UVC start callback
            continue;
        }

        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb)
        {
            vTaskDelay(1);
            continue;
        }
        if (fb->format != PIXFORMAT_GRAYSCALE)
        {
            if (!warned)
            {
                ESP_LOGE(UVC_STREAM_TAG, "Rice encoder needs GRAYSCALE frames, camera gave format %d", (int)fb->format);
                warned = true;
            }
            esp_camera_fb_return(fb);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        const int idx = claim_free_slot();
        const rice_params_t params = {
            .width = static_cast<uint16_t>(fb->width),
            .height = static_cast<uint16_t>(fb->height),
            .predictor = RICE_MED,
            .shift = CONFIG_UVC_RICE_SHIFT,
        };
        const size_t encoded = rice_encode(&params, fb->buf, fb->len, s_slots[idx].buf, s_slot_cap);
        s_slots[idx].len = encoded;
        s_slots[idx].width = params.width;
        s_slots[idx].height = params.height;
        s_slots[idx].timestamp = fb->timestamp;
        const size_t raw_len = fb->len;
        esp_camera_fb_return(fb);

        taskENTER_CRITICAL(&s_lock);
        s_writing = -1;
        if (encoded)
        {
            s_latest = idx;
        }
        taskEXIT_CRITICAL(&s_lock);

        if (encoded)
        {
            xSemaphoreGive(s_new_frame);
        }
        else
        {
            ESP_LOGE(UVC_STREAM_TAG, "Rice encode failed (%ux%u, %u bytes)", (unsigned)params.width, (unsigned)params.height, (unsigned)raw_len);
        }
    }
}

static esp_err_t init(uint16_t width, uint16_t height, size_t max_frame)
{
    s_slot_cap = rice_bound(width, height);
    if (s_slot_cap == 0 || s_slot_cap > max_frame)
    {
        ESP_LOGE(UVC_STREAM_TAG, "Rice frame bound %u does not fit the UVC buffer (%u)", (unsigned)s_slot_cap, (unsigned)max_frame);
        return ESP_FAIL;
    }
    for (auto& slot : s_slots)
    {
        // PSRAM keeps ~180 KB out of internal RAM; fall back to any memory.
        slot.buf = static_cast<uint8_t*>(heap_caps_malloc(s_slot_cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!slot.buf)
        {
            slot.buf = static_cast<uint8_t*>(malloc(s_slot_cap));
        }
        if (!slot.buf)
        {
            ESP_LOGE(UVC_STREAM_TAG, "Allocating %u byte Rice slot failed", (unsigned)s_slot_cap);
            return ESP_ERR_NO_MEM;
        }
    }
    s_new_frame = xSemaphoreCreateBinary();
    if (!s_new_frame)
    {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(encoder_task, "rice_enc", 4096, nullptr, ENCODER_PRIORITY, &s_task, ENCODER_CORE) != pdPASS)
    {
        s_task = nullptr;
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(UVC_STREAM_TAG, "GCF1 Rice encoder on core %d (shift %d), %d x %u byte slots", ENCODER_CORE, CONFIG_UVC_RICE_SHIFT, NUM_SLOTS,
             (unsigned)s_slot_cap);
    return ESP_OK;
}

static void start()
{
    taskENTER_CRITICAL(&s_lock);
    s_latest = s_sending = -1;
    taskEXIT_CRITICAL(&s_lock);
    xSemaphoreTake(s_new_frame, 0);  // drop a frame left from a previous stream
    s_streaming.store(true);
    xTaskNotifyGive(s_task);
}

static void stop()
{
    s_streaming.store(false);
}

// Called from the UVC task: hand over the newest frame not yet sent.
static uvc_fb_t* fb_get()
{
    if (xSemaphoreTake(s_new_frame, pdMS_TO_TICKS(200)) != pdTRUE)
    {
        return nullptr;
    }
    taskENTER_CRITICAL(&s_lock);
    const int idx = s_latest;
    s_sending = idx;
    s_latest = -1;
    taskEXIT_CRITICAL(&s_lock);
    if (idx < 0)
    {
        return nullptr;
    }
    s_fb.buf = s_slots[idx].buf;
    s_fb.len = s_slots[idx].len;
    s_fb.width = s_slots[idx].width;
    s_fb.height = s_slots[idx].height;
    s_fb.format = UVC_FORMAT_JPEG;  // GCF1 rides in the MJPEG format slot
    s_fb.timestamp = s_slots[idx].timestamp;
    return &s_fb;
}

// The UVC component copies the frame into its transfer buffer before returning it.
static void fb_return()
{
    taskENTER_CRITICAL(&s_lock);
    s_sending = -1;
    taskEXIT_CRITICAL(&s_lock);
}
}  // namespace RicePipeline
#endif

// Tracks whether a frame has been handed to TinyUSB and not yet returned.
// File scope so both get_cb and return_cb can access it safely.
static bool s_frame_inflight = false;

extern "C"
{
    static char serial_number_str[13];

    const char* get_uvc_device_name()
    {
        return deviceConfig->getMDNSConfig().hostname.c_str();
    }

    const char* get_serial_number(void)
    {
        if (serial_number_str[0] == '\0')
        {
            uint8_t mac_address[6];
            esp_err_t result = esp_efuse_mac_get_default(mac_address);
            if (result != ESP_OK)
            {
                ESP_LOGE(UVC_STREAM_TAG, "Failed to get MAC address of the board, returning default serial number");
                return CONFIG_TUSB_SERIAL_NUM;
            }

            // 12 hex chars without separators
            snprintf(serial_number_str, sizeof(serial_number_str), "%02X%02X%02X%02X%02X%02X", mac_address[0], mac_address[1], mac_address[2], mac_address[3],
                     mac_address[4], mac_address[5]);
        }
        return serial_number_str;
    }
}

// single definition of shared framebuffer storage
UVCStreamHelpers::fb_t UVCStreamHelpers::s_fb = {};

static esp_err_t UVCStreamHelpers::camera_start_cb(uvc_format_t format, int width, int height, int rate, void* cb_ctx)
{
    ESP_LOGI(UVC_STREAM_TAG, "Camera Start");
    ESP_LOGI(UVC_STREAM_TAG, "Format: %d, width: %d, height: %d, rate: %d", format, width, height, rate);
    framesize_t frame_size = FRAMESIZE_QVGA;

    if (format != UVC_FORMAT_JPEG)
    {
        ESP_LOGE(UVC_STREAM_TAG, "Only support MJPEG format");
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (width == 240 && height == 240)
    {
        frame_size = FRAMESIZE_240X240;
    }
    else
    {
        ESP_LOGE(UVC_STREAM_TAG, "Unsupported frame size %dx%d", width, height);
        return ESP_ERR_NOT_SUPPORTED;
    }

    cameraHandler->setCameraResolution(frame_size);

#if CONFIG_UVC_RICE_ENCODER
    if (RicePipeline::active())
    {
        RicePipeline::start();
    }
#endif

    SendStreamEvent(eventQueue, StreamState_e::Stream_ON);

    return ESP_OK;
}

static void UVCStreamHelpers::camera_stop_cb(void* cb_ctx)
{
    (void)cb_ctx;
#if CONFIG_UVC_RICE_ENCODER
    if (RicePipeline::active())
    {
        RicePipeline::stop();
    }
#endif
    if (s_fb.cam_fb_p)
    {
        esp_camera_fb_return(s_fb.cam_fb_p);
        s_fb.cam_fb_p = nullptr;
    }

    SendStreamEvent(eventQueue, StreamState_e::Stream_OFF);
}

static uvc_fb_t* UVCStreamHelpers::camera_fb_get_cb(void* cb_ctx)
{
    auto* mgr = static_cast<UVCStreamManager*>(cb_ctx);

#if CONFIG_UVC_RICE_ENCODER
    if (RicePipeline::active())
    {
        return RicePipeline::fb_get();
    }
#endif

    // Guard against requesting a new frame while previous is still in flight.
    // This was causing intermittent corruption/glitches because the pointer
    // to the underlying camera buffer was overwritten before TinyUSB returned it.

    // --- Frame pacing BEFORE grabbing a new camera frame ---
    static int64_t next_deadline_us = 0;                          // next permitted capture time
    static int rem_acc = 0;                                       // fractional remainder accumulator
    static const int target_fps = 60;                             // desired FPS
    static const int64_t us_per_sec = 1000000;                    // 1e6 microseconds
    static const int base_interval_us = us_per_sec / target_fps;  // 16666
    static const int rem_us = us_per_sec % target_fps;            // 40 (distributed)

    const int64_t now_us = esp_timer_get_time();
    if (next_deadline_us == 0)
    {
        // First allowed capture immediately
        next_deadline_us = now_us;
    }

    // If a frame is still being transmitted or we are too early, just signal no frame
    if (s_frame_inflight || now_us < next_deadline_us)
    {
        return nullptr;  // host will poll again
    }

    // Acquire a fresh frame only when allowed and no frame in flight
    camera_fb_t* cam_fb = esp_camera_fb_get();
    if (!cam_fb)
    {
        return nullptr;
    }

    s_fb.cam_fb_p = cam_fb;
    s_fb.uvc_fb.buf = cam_fb->buf;
    s_fb.uvc_fb.len = cam_fb->len;
    s_fb.uvc_fb.width = cam_fb->width;
    s_fb.uvc_fb.height = cam_fb->height;
    s_fb.uvc_fb.format = UVC_FORMAT_JPEG;
    s_fb.uvc_fb.timestamp = cam_fb->timestamp;


    // Validate size fits into transfer buffer
    if (mgr && s_fb.uvc_fb.len > mgr->getUvcBufferSize())
    {
        ESP_LOGE(UVC_STREAM_TAG, "Frame size %d exceeds UVC buffer size %u", (int)s_fb.uvc_fb.len, (unsigned)mgr->getUvcBufferSize());
        esp_camera_fb_return(cam_fb);
        s_fb.cam_fb_p = nullptr;
        return nullptr;
    }

    // Schedule next frame time (distribute remainder for exact long‑term 60.000 fps)
    rem_acc += rem_us;
    int extra_us = 0;
    if (rem_acc >= target_fps)
    {
        rem_acc -= target_fps;
        extra_us = 1;
    }
    const int64_t candidate_next = next_deadline_us + base_interval_us + extra_us;
    next_deadline_us = (candidate_next < now_us) ? now_us : candidate_next;

    s_frame_inflight = true;
    return &s_fb.uvc_fb;
}

static void UVCStreamHelpers::camera_fb_return_cb(uvc_fb_t* fb, void* cb_ctx)
{
    (void)cb_ctx;
#if CONFIG_UVC_RICE_ENCODER
    if (RicePipeline::active())
    {
        RicePipeline::fb_return();
        return;
    }
#endif
    assert(fb == &s_fb.uvc_fb);
    if (s_fb.cam_fb_p)
    {
        esp_camera_fb_return(s_fb.cam_fb_p);
        s_fb.cam_fb_p = nullptr;
    }
    s_frame_inflight = false;
}

esp_err_t UVCStreamManager::setup()
{
    ESP_LOGI(UVC_STREAM_TAG, "Setting up UVC Stream");
    // Allocate a fixed-size transfer buffer (compile-time constant)
    uvc_buffer_size = UVCStreamManager::UVC_MAX_FRAMESIZE_SIZE;
    uvc_buffer = static_cast<uint8_t*>(malloc(uvc_buffer_size));
    if (uvc_buffer == nullptr)
    {
        ESP_LOGE(UVC_STREAM_TAG, "Allocating buffer for UVC Device failed");
        return ESP_FAIL;
    }

    uvc_device_config_t config = {
        .uvc_buffer = uvc_buffer,
        .uvc_buffer_size = UVCStreamManager::UVC_MAX_FRAMESIZE_SIZE,
        .start_cb = UVCStreamHelpers::camera_start_cb,
        .fb_get_cb = UVCStreamHelpers::camera_fb_get_cb,
        .fb_return_cb = UVCStreamHelpers::camera_fb_return_cb,
        .stop_cb = UVCStreamHelpers::camera_stop_cb,
        .cb_ctx = this,
    };

#if CONFIG_UVC_RICE_ENCODER
    // CameraManager switches the sensor to GRAYSCALE only for Rice UVC mode.
    if (const sensor_t* sensor = esp_camera_sensor_get(); sensor && sensor->pixformat == PIXFORMAT_GRAYSCALE)
    {
        if (esp_err_t err = RicePipeline::init(CONFIG_UVC_CAM1_FRAMESIZE_WIDTH, CONFIG_UVC_CAM1_FRAMESIZE_HEIGT, uvc_buffer_size); err != ESP_OK)
        {
            ESP_LOGE(UVC_STREAM_TAG, "Rice pipeline setup failed: %s", esp_err_to_name(err));
            return err;
        }
    }
#endif

    esp_err_t ret = uvc_device_config(0, &config);
    if (ret != ESP_OK)
    {
        ESP_LOGE(UVC_STREAM_TAG, "Configuring UVC Device failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(UVC_STREAM_TAG, "Configured UVC Device");

    ESP_LOGI(UVC_STREAM_TAG, "Initializing UVC Device");
    ret = uvc_device_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(UVC_STREAM_TAG, "Initializing UVC Device failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(UVC_STREAM_TAG, "Initialized UVC Device");

    // Initial state is OFF
    SendStreamEvent(eventQueue, StreamState_e::Stream_OFF);

    return ESP_OK;
}

esp_err_t UVCStreamManager::start()
{
    ESP_LOGI(UVC_STREAM_TAG, "Starting UVC streaming");
    // UVC device is already initialized in setup(), just log that we're starting
    return ESP_OK;
}

#endif