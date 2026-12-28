// Copyright 2026 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "flowstate_zed/spawner_node.h"

#include <algorithm>
#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "absl/synchronization/mutex.h"
#include "flowstate_zed/adapter_node.h"
#include "flowstate_zed/camera_discovery.h"
#include "flowstate_zed/zed_parameters.h"
#include "rclcpp/rclcpp.hpp"
#include "sl/Camera.hpp"
#include "sl/CameraOne.hpp"
#include "snapshot_interfaces/msg/discovered_camera.hpp"
#include "snapshot_interfaces/srv/discover.hpp"

namespace flowstate_zed {
namespace {

constexpr std::chrono::milliseconds kSleepStep(100);
constexpr std::chrono::seconds kUpdatePeriod(1);
// Time left to the camera between an adapter's exit and its replacement.
constexpr std::chrono::seconds kRespawnCooldown(2);

// Sleeps for `duration` in small steps so SIGTERM ends waits promptly.
bool SleepWhileOk(std::chrono::milliseconds duration) {
  for (std::chrono::milliseconds elapsed(0); elapsed < duration;
       elapsed += kSleepStep) {
    if (!rclcpp::ok()) return false;
    std::this_thread::sleep_for(std::min(kSleepStep, duration - elapsed));
  }
  return rclcpp::ok();
}

CameraModel ToCameraModel(sl::MODEL model) {
  switch (model) {
    case sl::MODEL::ZED_X:
      return CameraModel::kZedX;
    case sl::MODEL::ZED_XM:
      return CameraModel::kZedXMini;
    case sl::MODEL::ZED_X_NANO:
      return CameraModel::kZedXNano;
    case sl::MODEL::ZED_XONE_GS:
      return CameraModel::kZedXOneGs;
    default:
      return CameraModel::kUnsupported;
  }
}

// Appends the supported `devices` to `out`. Unsupported ones are skipped, with
// a warning if `warn_unsupported`.
void AppendRawDevices(const std::vector<sl::DeviceProperties>& devices,
                      bool warn_unsupported, const rclcpp::Logger& logger,
                      std::vector<RawDevice>& out) {
  for (const sl::DeviceProperties& device : devices) {
    const CameraModel model = ToCameraModel(device.camera_model);
    if (model == CameraModel::kUnsupported) {
      if (warn_unsupported) {
        RCLCPP_WARN(logger, "Ignoring unsupported camera %u (%s)",
                    device.serial_number,
                    sl::toString(device.camera_model).c_str());
      }
      continue;
    }
    out.push_back({
        .serial_number = device.serial_number,
        .model = model,
        .available = device.camera_state == sl::CAMERA_STATE::AVAILABLE,
    });
  }
}

std::vector<DiscoveredCamera> EnumerateCameras(const rclcpp::Logger& logger,
                                               bool allow_gmsl_reset) {
  const auto enumerate_pass = [&logger](int attempt) -> DiscoveryPass {
    const bool warn_unsupported = attempt == 0;
    std::vector<RawDevice> raw_devices;
    AppendRawDevices(sl::Camera::getDeviceList(), warn_unsupported, logger,
                     raw_devices);
    if (!rclcpp::ok()) return {};
    AppendRawDevices(sl::CameraOne::getDeviceList(), warn_unsupported, logger,
                     raw_devices);
    if (!rclcpp::ok()) return {};
    return CollectSupportedDevices(raw_devices);
  };

  const auto reboot_gmsl = [&logger, allow_gmsl_reset]() {
    if (!allow_gmsl_reset) return false;
    RCLCPP_WARN(logger,
                "GMSL camera unavailable or missing at startup; resetting "
                "Argus via ZEDX_Daemon");
    const sl::ERROR_CODE err = sl::Camera::reboot(sl::INPUT_TYPE::GMSL);
    if (err != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_WARN(logger, "GMSL reset returned %s", sl::toString(err).c_str());
    }
    // A reset that reports an error can still have restarted cameras.
    return true;
  };

  std::vector<DiscoveredCamera> cameras =
      SettleDevices({.enumerate_pass = enumerate_pass,
                     .reboot_gmsl = reboot_gmsl,
                     .sleep_while_ok = SleepWhileOk,
                     .is_ok = []() { return rclcpp::ok(); }});
  if (!rclcpp::ok()) return {};
  if (cameras.empty()) {
    RCLCPP_ERROR(logger, "No ZED X cameras found. Will look again.");
    return cameras;
  }
  for (const DiscoveredCamera& camera : cameras) {
    RCLCPP_INFO(logger, "Found %s camera %s", DriverType(camera.model).c_str(),
                Serial(camera).c_str());
  }
  return cameras;
}

}  // namespace

SpawnerNode::SpawnerNode() : rclcpp::Node("zed_spawner") {
  using snapshot_interfaces::srv::Discover;
  discover_service_ = create_service<Discover>(
      "/cameras/discover",
      [this](std::shared_ptr<rmw_request_id_t>,
             std::shared_ptr<Discover::Request>,
             std::shared_ptr<Discover::Response> response) {
        RCLCPP_INFO_ONCE(get_logger(),
                         "Discover service called (logging once)");
        absl::MutexLock lock(&nodes_mutex_);
        response->cameras.reserve(cameras_.size());
        for (const DiscoveredCamera& discovered : cameras_) {
          snapshot_interfaces::msg::DiscoveredCamera camera;
          camera.driver_type = DriverType(discovered.model);
          camera.camera_id = Serial(discovered);
          response->cameras.push_back(std::move(camera));
        }
        response->success = true;
      });
  update_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_ = create_wall_timer(
      kUpdatePeriod, [this]() { UpdateCameras(); }, update_group_);
}

SpawnerNode::~SpawnerNode() {
  timer_.reset();
  discover_service_.reset();
  std::vector<std::shared_ptr<AdapterNode>> nodes_to_destroy;
  {
    absl::MutexLock lock(&nodes_mutex_);
    nodes_to_destroy = std::move(spawned_nodes_);
  }
  nodes_to_destroy.clear();
  RCLCPP_INFO(get_logger(), "Camera SpawnerNode shutdown complete");
}

bool SpawnerNode::EnsureCamerasDiscovered() {
  bool enumerate = false;
  bool allow_gmsl_reset = false;
  {
    absl::MutexLock lock(&nodes_mutex_);
    enumerate = cameras_.empty();
    if (enumerate) {
      allow_gmsl_reset = !enumeration_attempted_;
      enumeration_attempted_ = true;
    }
  }
  if (!enumerate) return true;
  // No camera is known, so no capture is running that this could disturb.
  std::vector<DiscoveredCamera> found =
      EnumerateCameras(get_logger(), allow_gmsl_reset);
  if (found.empty()) return false;
  absl::MutexLock lock(&nodes_mutex_);
  cameras_ = std::move(found);
  stream_ports_ = AssignStereoStreamPorts(cameras_);
  return true;
}

std::vector<DiscoveredCamera> SpawnerNode::ReapExitedAndCollectMissing() {
  std::vector<std::shared_ptr<AdapterNode>> exited;
  std::vector<DiscoveredCamera> to_spawn;
  {
    absl::MutexLock lock(&nodes_mutex_);
    const std::chrono::steady_clock::time_point now =
        std::chrono::steady_clock::now();
    for (auto it = spawned_nodes_.begin(); it != spawned_nodes_.end();) {
      if (!(*it)->HasExitedThread()) {
        ++it;
        continue;
      }
      const std::string serial = (*it)->GetSerial();
      RCLCPP_INFO(get_logger(), "Camera %s thread exited. Removing node.",
                  serial.c_str());
      respawn_after_[serial] = now + kRespawnCooldown;
      exited.push_back(std::move(*it));
      it = spawned_nodes_.erase(it);
    }
    for (const DiscoveredCamera& camera : cameras_) {
      const std::string serial = Serial(camera);
      const bool spawned = std::ranges::any_of(
          spawned_nodes_, [&serial](const std::shared_ptr<AdapterNode>& node) {
            return node->GetSerial() == serial;
          });
      const auto cooldown = respawn_after_.find(serial);
      const bool cooling_down =
          cooldown != respawn_after_.end() && now < cooldown->second;
      if (!spawned && !cooling_down) {
        to_spawn.push_back(camera);
      }
    }
  }
  // Destroying an adapter joins its thread: not under the lock.
  exited.clear();
  return to_spawn;
}

void SpawnerNode::UpdateCameras() {
  if (!rclcpp::ok() || !EnsureCamerasDiscovered()) return;

  for (const DiscoveredCamera& camera : ReapExitedAndCollectMissing()) {
    if (!rclcpp::ok()) return;
    const std::string serial = Serial(camera);
    int stream_port = kStreamServerBasePort;
    {
      absl::MutexLock lock(&nodes_mutex_);
      if (const auto it = stream_ports_.find(camera.serial_number);
          it != stream_ports_.end()) {
        stream_port = it->second;
      }
    }
    if (IsStereo(camera.model)) {
      RCLCPP_INFO(
          get_logger(), "Spawning adapter for %s camera %s (stream port %d)",
          DriverType(camera.model).c_str(), serial.c_str(), stream_port);
    } else {
      RCLCPP_INFO(get_logger(), "Spawning adapter for %s camera %s",
                  DriverType(camera.model).c_str(), serial.c_str());
    }
    try {
      std::shared_ptr<AdapterNode> node =
          std::make_shared<AdapterNode>(camera, stream_port);
      absl::MutexLock lock(&nodes_mutex_);
      spawned_nodes_.push_back(std::move(node));
    } catch (const std::exception& e) {
      // For example when rclcpp is shut down meanwhile. The timer will retry
      // this camera on its next pass.
      RCLCPP_ERROR(get_logger(), "Could not create adapter for camera %s: %s",
                   serial.c_str(), e.what());
    }
  }
}

}  // namespace flowstate_zed
