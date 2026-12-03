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

#include "flowstate_zed/camera_discovery.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "absl/functional/function_ref.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/string_view.h"
#include "absl/types/span.h"

namespace flowstate_zed {

std::optional<DiscoveredCamera> ClassifyDevice(const RawDevice& device) {
  DiscoveredCamera camera;
  camera.serial = std::to_string(device.serial_number);
  camera.serial_number = device.serial_number;
  switch (device.model) {
    case CameraModel::kZedX:
      camera.driver_type = "zed_x";
      camera.wrapper_model = "zedx";
      return camera;
    case CameraModel::kZedXMini:
      camera.driver_type = "zed_x_mini";
      camera.wrapper_model = "zedxm";
      return camera;
    case CameraModel::kZedXNano:
      camera.driver_type = "zed_x_nano";
      camera.wrapper_model = "zedxnano";
      return camera;
    case CameraModel::kZedXOneGs:
      camera.driver_type = "zed_x_one_gs";
      camera.wrapper_model = "zedxonegs";
      camera.stereo = false;
      return camera;
    case CameraModel::kUnsupported:
      return std::nullopt;
  }
  return std::nullopt;
}

DiscoveryPass CollectSupportedDevices(absl::Span<const RawDevice> devices) {
  DiscoveryPass pass;
  for (const RawDevice& device : devices) {
    std::optional<DiscoveredCamera> camera = ClassifyDevice(device);
    if (!camera) continue;
    if (device.serial_number == 0) {
      pass.any_unavailable = true;
      continue;
    }
    if (!device.available) {
      pass.any_unavailable = true;
    }
    const bool known =
        std::ranges::any_of(pass.cameras, [&camera](const DiscoveredCamera& c) {
          return c.serial_number == camera->serial_number;
        });
    if (!known) {
      pass.cameras.push_back(std::move(*camera));
    }
  }
  return pass;
}

namespace {

struct FallbackPass {
  std::vector<DiscoveredCamera> cameras;
  bool all_available = false;

  void Update(std::vector<DiscoveredCamera> candidate, bool ready) {
    if (candidate.empty()) return;
    const bool better =
        ready != all_available ? ready : candidate.size() >= cameras.size();
    if (!better) return;
    cameras = std::move(candidate);
    all_available = ready;
  }

  void Clear() {
    cameras.clear();
    all_available = false;
  }
};

bool PrepareNextAttempt(bool ready, bool* reset_attempted,
                        FallbackPass* fallback,
                        const SettleCallbacks& callbacks,
                        const SettleConfig& config) {
  if (!ready && !*reset_attempted) {
    *reset_attempted = true;
    callbacks.reboot_gmsl();
    fallback->Clear();
  }
  return callbacks.sleep_while_ok(ready ? config.settle_delay
                                        : config.retry_delay);
}

}  // namespace

std::vector<DiscoveredCamera> SettleDevices(const SettleCallbacks& callbacks,
                                            const SettleConfig& config) {
  FallbackPass fallback;
  std::optional<size_t> stable_ready_count;
  bool reset_attempted = false;

  for (int attempt = 0; attempt < config.max_attempts && callbacks.is_ok();
       ++attempt) {
    DiscoveryPass pass = callbacks.enumerate_pass(attempt);
    if (!callbacks.is_ok()) return {};

    const bool ready = !pass.cameras.empty() && !pass.any_unavailable;
    if (ready && stable_ready_count == pass.cameras.size()) {
      return pass.cameras;
    }

    const size_t camera_count = pass.cameras.size();
    fallback.Update(std::move(pass.cameras), ready);
    stable_ready_count =
        ready ? std::optional<size_t>(camera_count) : std::nullopt;

    if (attempt + 1 >= config.max_attempts) break;
    if (!PrepareNextAttempt(ready, &reset_attempted, &fallback, callbacks,
                            config)) {
      return {};
    }
  }
  if (!callbacks.is_ok()) return {};
  return fallback.cameras;
}

std::string WrapperNamespace(const DiscoveredCamera& camera) {
  return absl::StrCat("/zed/camera_", camera.serial);
}

std::string ColorImageTopic(const DiscoveredCamera& camera) {
  return absl::StrCat(WrapperNamespace(camera), "/", kWrapperNodeName,
                      camera.stereo ? "/left" : "/rgb", "/color/raw/image");
}

std::string RightImageTopic(const DiscoveredCamera& camera) {
  return absl::StrCat(WrapperNamespace(camera), "/", kWrapperNodeName,
                      "/right/color/raw/image");
}

std::string InfoTopic(absl::string_view image_topic) {
  // ".../raw/image" -> ".../raw/camera_info".
  const size_t slash = image_topic.rfind('/');
  if (slash == absl::string_view::npos) {
    return "camera_info";
  }
  return absl::StrCat(image_topic.substr(0, slash), "/camera_info");
}

}  // namespace flowstate_zed
