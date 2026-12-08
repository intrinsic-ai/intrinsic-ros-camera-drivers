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

bool IsStereo(CameraModel model) {
  switch (model) {
    case CameraModel::kZedX:
    case CameraModel::kZedXMini:
    case CameraModel::kZedXNano:
      return true;
    case CameraModel::kZedXOneGs:
    case CameraModel::kUnsupported:
      return false;
  }
  return false;
}

std::string DriverType(CameraModel model) {
  switch (model) {
    case CameraModel::kZedX:
      return "zed_x";
    case CameraModel::kZedXMini:
      return "zed_x_mini";
    case CameraModel::kZedXNano:
      return "zed_x_nano";
    case CameraModel::kZedXOneGs:
      return "zed_x_one_gs";
    case CameraModel::kUnsupported:
      return "";
  }
  return "";
}

std::string WrapperModel(CameraModel model) {
  switch (model) {
    case CameraModel::kZedX:
      return "zedx";
    case CameraModel::kZedXMini:
      return "zedxm";
    case CameraModel::kZedXNano:
      return "zedxnano";
    case CameraModel::kZedXOneGs:
      return "zedxonegs";
    case CameraModel::kUnsupported:
      return "";
  }
  return "";
}

std::string Serial(const DiscoveredCamera& camera) {
  return std::to_string(camera.serial_number);
}

DiscoveryPass CollectSupportedDevices(absl::Span<const RawDevice> devices) {
  DiscoveryPass pass;
  for (const RawDevice& device : devices) {
    if (device.model == CameraModel::kUnsupported) continue;
    if (device.serial_number == 0) {
      pass.any_unavailable = true;
      continue;
    }
    if (!device.available) {
      pass.any_unavailable = true;
    }
    const bool known =
        std::ranges::any_of(pass.cameras, [&device](const DiscoveredCamera& c) {
          return c.serial_number == device.serial_number;
        });
    if (!known) {
      pass.cameras.push_back(
          {.serial_number = device.serial_number, .model = device.model});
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
    if (callbacks.reboot_gmsl()) {
      fallback->Clear();
    }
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
  return absl::StrCat("/zed/camera_", camera.serial_number);
}

std::string ColorImageTopic(const DiscoveredCamera& camera) {
  return absl::StrCat(WrapperNamespace(camera), "/", kWrapperNodeName,
                      IsStereo(camera.model) ? "/left" : "/rgb",
                      "/color/raw/image");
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
