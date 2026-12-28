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

// The adapter's ROS parameters, the camera settings they map to, and the
// wrapper parameters and node options built from those settings.

#ifndef FLOWSTATE_ZED_ZED_PARAMETERS_H_
#define FLOWSTATE_ZED_ZED_PARAMETERS_H_

#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "absl/functional/function_ref.h"
#include "absl/strings/string_view.h"
#include "absl/types/span.h"
#include "flowstate_zed/camera_discovery.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

namespace flowstate_zed {

// Like all its parameters, the wrapper declares this one in initNode(), not in
// its constructor.
inline constexpr absl::string_view kWrapperFrameRate =
    "general.grab_frame_rate";

inline constexpr std::chrono::microseconds kExposureMin{28};
inline constexpr std::chrono::microseconds kExposureMax{30000};
inline constexpr double kExposureMinS =
    std::chrono::duration<double>(kExposureMin).count();
inline constexpr double kExposureMaxS =
    std::chrono::duration<double>(kExposureMax).count();
inline constexpr int64_t kGainMinMdb = 1000;
inline constexpr int64_t kGainMaxMdb = 16000;
inline constexpr double kGainMinDb = kGainMinMdb * 1e-3;
inline constexpr double kGainMaxDb = kGainMaxMdb * 1e-3;
inline constexpr double kGainDefaultDb = kGainMinDb;
inline constexpr double kFps15 = 15.0;
inline constexpr double kFps30 = 30.0;
inline constexpr double kFps60 = 60.0;
inline constexpr double kFpsStep = 15.0;
inline constexpr double kFpsDefault = kFps30;
inline constexpr int64_t kExposureCompensationMin = 0;
inline constexpr int64_t kExposureCompensationMax = 100;
inline constexpr int64_t kExposureCompensationDefault = 50;
inline constexpr int64_t kAeAntibandingMin = 0;
inline constexpr int64_t kAeAntibandingMax = 3;
inline constexpr int64_t kAeAntibandingDefault = 1;
inline constexpr int64_t kWhiteBalanceMinK = 2800;
inline constexpr int64_t kWhiteBalanceMaxK = 6500;
inline constexpr int64_t kWhiteBalanceStepK = 100;
inline constexpr int64_t kWhiteBalanceDefaultK = 4200;
// The wrapper takes video.whitebalance_temperature in 100 K units (28..65).
inline constexpr int64_t kWhiteBalanceWrapperUnitK = 100;
inline constexpr int64_t kGammaMin = 1;
inline constexpr int64_t kGammaMax = 9;
inline constexpr int64_t kGammaDefault = 8;
inline constexpr int64_t kSaturationMin = 0;
inline constexpr int64_t kSaturationMax = 8;
inline constexpr int64_t kSaturationDefault = 4;
inline constexpr int64_t kSharpnessMin = 0;
inline constexpr int64_t kSharpnessMax = 8;
inline constexpr int64_t kSharpnessDefault = 4;
inline constexpr int64_t kDenoisingMin = 0;
inline constexpr int64_t kDenoisingMax = 100;
inline constexpr int64_t kDenoisingDefault = 50;

// Digital gain stays at 1 (no ISP amplification) in both automatic and manual
// modes, matching common_mono.yaml and zedx_ar0234.isp. In automatic mode,
// analog gain is capped at 1.5 dB (1500 mdB) so the Argus AEC/AGC loop uses
// shutter time up to 30 ms before raising sensor gain.
inline constexpr int64_t kManualDigitalGain = 1;
inline constexpr int64_t kAutoGainMaxMdb = 1500;

// Stream server defaults used when `enable_streaming` is called on a stereo
// wrapper. Streaming stays off until requested.
inline constexpr int kStreamServerBasePort = 30000;
inline constexpr int kStreamServerPortStride = 2;
inline constexpr absl::string_view kStreamServerCodec = "H265";
inline constexpr int64_t kStreamServerBitrateKbps = 40000;
inline constexpr int64_t kStreamServerChunkSizeBytes = 1400;
inline constexpr int64_t kStreamServerGopSize = 15;

// Atomic snapshot of the adapter's ROS parameters, already converted to the
// wrapper's units where they differ.
struct CameraSettings {
  bool auto_exposure = true;
  std::chrono::microseconds exposure = kExposureMax;
  int64_t gain_mdb = kGainMinMdb;
  int64_t fps = static_cast<int64_t>(kFpsDefault);
  int64_t exposure_compensation = kExposureCompensationDefault;
  int64_t ae_antibanding = kAeAntibandingDefault;
  bool auto_white_balance = true;
  int64_t white_balance_100k =
      kWhiteBalanceDefaultK / kWhiteBalanceWrapperUnitK;
  int64_t gamma = kGammaDefault;
  int64_t saturation = kSaturationDefault;
  int64_t sharpness = kSharpnessDefault;
  int64_t denoising = kDenoisingDefault;

  bool operator==(const CameraSettings&) const = default;
};

// Upper bound choice for stereo (ZedCamera) automatic exposure/gain ranges.
// ZedCamera skips setCameraSettings() when the SDK's cached range equals the
// target, so alternating between kFull and kTrimmed (1 unit lower) on manual ->
// auto transitions forces the SDK write. Has no effect on mono wrappers.
enum class AutoRangeBound {
  kFull,
  kTrimmed,
};

// Tracks stereo (ZedCamera) auto-exposure range alternation across manual ->
// auto transitions.
class StereoAutoRangeState {
 public:
  // Records the mode a new wrapper starts in. Does not change bound().
  void ResetAutoExposure(bool enabled) { last_auto_exposure_ = enabled; }

  // Records a switch of automatic exposure to `enabled` and flips bound() if
  // the switch is from manual to automatic. Returns bound().
  AutoRangeBound SetAutoExposure(bool enabled);

  // Current upper-bound mode for stereo automatic ranges.
  [[nodiscard]] AutoRangeBound bound() const { return bound_; }

 private:
  bool last_auto_exposure_ = true;
  AutoRangeBound bound_ = AutoRangeBound::kFull;
};

// Round to the nearest integer unit.
[[nodiscard]] std::chrono::microseconds SecondsToMicroseconds(double seconds);
[[nodiscard]] int64_t DecibelsToMillidecibels(double decibels);

// Returns true if `parameters` holds a parameter called `name`.
[[nodiscard]] bool HasParameter(absl::Span<const rclcpp::Parameter> parameters,
                                absl::string_view name);

// Declares the adapter's twelve parameters on `node` with their defaults and
// ranges.
void DeclareAdapterParameters(rclcpp::Node& node);

// Reads the parameters declared by DeclareAdapterParameters() from `node` in
// one atomic snapshot.
[[nodiscard]] CameraSettings ReadCameraSettings(const rclcpp::Node& node);

// Rejects what the parameter descriptors cannot: an `fps` other than 15, 30
// or 60, and a non-finite `fps`, `exposure` or `gain`. Range checks are left
// to the descriptors.
[[nodiscard]] rcl_interfaces::msg::SetParametersResult ValidateCameraParameters(
    absl::Span<const rclcpp::Parameter> parameters);

// Returns the wrapper's `video.*` parameters that put `settings` into effect
// on `camera`. A mono wrapper takes exposure and gain as an automatic flag plus
// a manual value; a stereo wrapper takes them as a range, which is collapsed to
// [x, x] for a manual value. `auto_range_bound` controls whether stereo
// automatic ranges lower their upper bounds by one unit (see AutoRangeBound)
// and has no effect on a mono wrapper.
[[nodiscard]] std::vector<rclcpp::Parameter> BuildWrapperVideoParameters(
    const DiscoveredCamera& camera, const CameraSettings& settings,
    AutoRangeBound auto_range_bound = AutoRangeBound::kFull);

// Filters `desired` to the parameters whose values differ from
// `get_current(name)`.
//
// When a mono wrapper's `video.auto_exposure` or `video.auto_analog_gain`
// changes, the range parameters that `desired` holds for that flag are kept
// as well, even if they look unchanged. `desired` holds them only while the
// flag is true. A manual value that the wrapper has not applied yet has
// already replaced the range the wrapper holds, while its range parameters
// still show the automatic range.
[[nodiscard]] std::vector<rclcpp::Parameter> DiffWrapperParameters(
    absl::Span<const rclcpp::Parameter> desired,
    absl::FunctionRef<rclcpp::ParameterValue(const std::string&)> get_current);

// Assigns distinct, even stream server ports starting at kStreamServerBasePort
// (stepping by kStreamServerPortStride) to each stereo camera in `cameras`,
// ordered deterministically by ascending serial_number. Mono cameras are
// omitted and duplicate serials are ignored.
[[nodiscard]] std::map<uint32_t, int> AssignStereoStreamPorts(
    absl::Span<const DiscoveredCamera> cameras);

// Returns the node options for the wrapper component of `camera`: the
// namespace `/zed/camera_<serial>` and node name kWrapperNodeName, the fixed
// capture and publishing configuration, the frame rate `settings.fps`, and
// the BuildWrapperVideoParameters() values (passing `auto_range_bound` through)
// as parameter overrides. For stereo cameras, also sets read-only
// `stream_server.*` defaults using `stream_port` (must be even).
[[nodiscard]] rclcpp::NodeOptions BuildWrapperOptions(
    const DiscoveredCamera& camera, const CameraSettings& settings,
    AutoRangeBound auto_range_bound = AutoRangeBound::kFull,
    int stream_port = kStreamServerBasePort);

}  // namespace flowstate_zed

#endif  // FLOWSTATE_ZED_ZED_PARAMETERS_H_
