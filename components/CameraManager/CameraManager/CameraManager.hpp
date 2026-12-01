#pragma once
#ifndef CAMERAMANAGER_HPP
#define CAMERAMANAGER_HPP

#include "driver/gpio.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include <ProjectConfig.hpp>
#include <StateManager.hpp>

#define OV5640_XCLK_FREQ_HZ CONFIG_CAMERA_WIFI_XCLK_FREQ

class CameraManager
{
   private:
    sensor_t* camera_sensor;
    std::shared_ptr<ProjectConfig> projectConfig;
    QueueHandle_t eventQueue;
    camera_config_t config;

   public:
    CameraManager(std::shared_ptr<ProjectConfig> projectConfig, QueueHandle_t eventQueue);
    int setCameraResolution(framesize_t frameSize);
    bool setupCamera();
    int setVFlip(int direction);
    int setHFlip(int direction);
    int setAutoExposure(bool enable);
    // call with every JPEG frame about to be sent, feeds the auto exposure metering
    static void meterFrame(const uint8_t* jpeg, size_t len);
    static void noteOversizeDrop();
    static void autoExposureStatus(char* out, size_t outSize);
    int setVieWindow(int offsetX, int offsetY, int outputX, int outputY);

   private:
    void loadConfigData();
    void setupCameraPinout();
    void setupCameraSensor();
};

#endif  // CAMERAMANAGER_HPP