#pragma once

#include <string>

#include "nanorpc/core/server.h"
#include "nanorpc/packer/nlohmann_msgpack.h"

using DeviceRpcServer = nanorpc::core::server<nanorpc::packer::nlohmann_msgpack>;

void installCrashHandler();  // Once per process, before the camera HAL loads
void initDeviceRuntime(const std::string& appPath);
void registerDeviceRpcHandlers(DeviceRpcServer& server);
void loadCameraCalibrations();
int firmwareMain(int argc, char** args);
