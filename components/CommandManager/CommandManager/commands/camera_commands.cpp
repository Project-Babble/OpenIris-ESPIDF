#include "camera_commands.hpp"

CommandResult updateCameraCommand(std::shared_ptr<DependencyRegistry> registry, const nlohmann::json& json)
{
    auto payload = json.get<UpdateCameraConfigPayload>();

    std::shared_ptr<ProjectConfig> projectConfig = registry->resolve<ProjectConfig>(DependencyType::project_config);
    auto oldConfig = projectConfig->getCameraConfig();
    projectConfig->setCameraConfig(
        payload.vflip.has_value() ? payload.vflip.value() : oldConfig.vflip, payload.framesize.has_value() ? payload.framesize.value() : oldConfig.framesize,
        payload.href.has_value() ? payload.href.value() : oldConfig.href, payload.quality.has_value() ? payload.quality.value() : oldConfig.quality,
        payload.brightness.has_value() ? payload.brightness.value() : oldConfig.brightness,
        payload.auto_exposure.has_value() ? payload.auto_exposure.value() : oldConfig.auto_exposure);

    // apply live so the change doesn't need a reboot
    if (payload.auto_exposure.has_value())
    {
        auto cameraManager = registry->resolve<CameraManager>(DependencyType::camera_manager);
        if (cameraManager)
            cameraManager->setAutoExposure(payload.auto_exposure.value() != 0);
    }

    return CommandResult::getSuccessResult("Config updated");
}

CommandResult getAutoExposureStatusCommand()
{
    char status[160];
    CameraManager::autoExposureStatus(status, sizeof(status));
    return CommandResult::getSuccessResult(status);
}