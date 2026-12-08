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

// SDK-free camera discovery: classifies the devices the ZED SDK enumerates,
// settles the device list over several enumeration passes, and names the
// wrapper's topics.

#ifndef FLOWSTATE_ZED_CAMERA_DISCOVERY_H_
#define FLOWSTATE_ZED_CAMERA_DISCOVERY_H_

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "absl/functional/function_ref.h"
#include "absl/strings/string_view.h"
#include "absl/types/span.h"

namespace flowstate_zed {

inline constexpr absl::string_view kWrapperNodeName = "zed_node";

enum class CameraModel {
  kZedX,
  kZedXMini,
  kZedXNano,
  kZedXOneGs,
  kUnsupported,
};

// SDK-independent view of one enumerated device.
struct RawDevice {
  uint32_t serial_number = 0;
  CameraModel model = CameraModel::kUnsupported;
  bool available = false;
};

// One supported ZED X camera ready to be managed by an AdapterNode. `model` is
// never kUnsupported.
struct DiscoveredCamera {
  uint32_t serial_number = 0;
  CameraModel model = CameraModel::kUnsupported;
};

// False for ZED X One models and for kUnsupported.
[[nodiscard]] bool IsStereo(CameraModel model);

// Flowstate driver_type and adapter node name prefix of `model` (for example
// `zed_x_nano`). Empty for kUnsupported.
[[nodiscard]] std::string DriverType(CameraModel model);

// The wrapper's `general.camera_model` value for `model` (for example
// `zedxnano`). Empty for kUnsupported.
[[nodiscard]] std::string WrapperModel(CameraModel model);

// Decimal serial number of `camera`: its Flowstate camera id.
[[nodiscard]] std::string Serial(const DiscoveredCamera& camera);

// The supported cameras seen in one enumeration pass.
struct DiscoveryPass {
  std::vector<DiscoveredCamera> cameras;
  // True if a supported device was not AVAILABLE or reported serial number 0.
  bool any_unavailable = false;
};

struct SettleConfig {
  int max_attempts = 5;
  // Wait before confirming a pass where all discovered cameras were AVAILABLE.
  std::chrono::milliseconds settle_delay{1000};
  // Wait before the pass that follows an empty pass or one with an
  // unavailable camera.
  std::chrono::milliseconds retry_delay{2000};
};

// Filters `devices` to supported models and deduplicates by `serial_number`.
// A device that reports serial number 0 is left out, because the wrapper reads
// serial number 0 as "open any camera".
[[nodiscard]] DiscoveryPass CollectSupportedDevices(
    absl::Span<const RawDevice> devices);

// The members do not own what they refer to. Build this struct in the
// SettleDevices() call itself, or from callables that outlive that call: a
// named SettleCallbacks built from temporary lambdas dangles.
struct SettleCallbacks {
  absl::FunctionRef<DiscoveryPass(int attempt)> enumerate_pass;
  // Starts a GMSL reset. Returns false if it did not start one.
  absl::FunctionRef<bool()> reboot_gmsl;
  absl::FunctionRef<bool(std::chrono::milliseconds)> sleep_while_ok;
  absl::FunctionRef<bool()> is_ok;
};

// Runs up to `config.max_attempts` enumeration passes. Returns the cameras of
// the first pass that has the same camera count as the pass before it, with
// every camera AVAILABLE in both.
//
// After the first pass that is empty or has an unavailable camera, calls
// `callbacks.reboot_gmsl` once if another attempt remains. If that started a
// reset, forgets the passes before it.
//
// If the attempts run out, returns the largest pass since the reset (if there
// was one), preferring passes whose cameras were all AVAILABLE and, among
// equals, the latest. That pass can contain unavailable cameras, and is empty
// if no such pass saw a camera.
//
// Returns {} if `callbacks.is_ok()` or `callbacks.sleep_while_ok()` returns
// false.
[[nodiscard]] std::vector<DiscoveredCamera> SettleDevices(
    const SettleCallbacks& callbacks, const SettleConfig& config = {});

// ROS namespace of `camera`'s wrapper component (`/zed/camera_<serial>`).
[[nodiscard]] std::string WrapperNamespace(const DiscoveredCamera& camera);

// Raw color image topic of `camera`'s wrapper: the left sensor of a stereo
// camera, the only sensor of a mono camera.
[[nodiscard]] std::string ColorImageTopic(const DiscoveredCamera& camera);

// Raw image topic of the right sensor of stereo camera `camera`.
[[nodiscard]] std::string RightImageTopic(const DiscoveredCamera& camera);

// CameraInfo topic published beside `image_topic`: the last path segment is
// replaced with `camera_info`.
[[nodiscard]] std::string InfoTopic(absl::string_view image_topic);

}  // namespace flowstate_zed

#endif  // FLOWSTATE_ZED_CAMERA_DISCOVERY_H_
