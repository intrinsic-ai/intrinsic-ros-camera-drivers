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

#include "flowstate_zed/zed_parameters.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "flowstate_zed/camera_discovery.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

namespace flowstate_zed {
namespace {

using ::rcl_interfaces::msg::SetParametersResult;
using ParameterMap = std::map<std::string, rclcpp::ParameterValue>;

ParameterMap ToMap(const std::vector<rclcpp::Parameter>& parameters) {
  ParameterMap map;
  for (const rclcpp::Parameter& parameter : parameters) {
    map[parameter.get_name()] = parameter.get_parameter_value();
  }
  return map;
}

// The names of `parameters`, in order.
std::vector<std::string> Names(
    const std::vector<rclcpp::Parameter>& parameters) {
  std::vector<std::string> names;
  for (const rclcpp::Parameter& parameter : parameters) {
    names.push_back(parameter.get_name());
  }
  return names;
}

DiscoveredCamera StereoCamera() {
  return {.serial_number = 92232809, .model = CameraModel::kZedXNano};
}

DiscoveredCamera MonoCamera() {
  return {.serial_number = 301985430, .model = CameraModel::kZedXOneGs};
}

// Keeps ROS initialized for the lifetime of a node declared after it.
struct ScopedRos {
  ScopedRos() { rclcpp::init(0, nullptr); }
  ~ScopedRos() { rclcpp::shutdown(); }
  ScopedRos(const ScopedRos&) = delete;
  ScopedRos& operator=(const ScopedRos&) = delete;
};

rclcpp::NodeOptions QuietNodeOptions() {
  return rclcpp::NodeOptions()
      .start_parameter_services(false)
      .start_parameter_event_publisher(false);
}

TEST(ZedParametersTest, UnitConversions) {
  EXPECT_EQ(SecondsToMicroseconds(kExposureMinS), kExposureMin);
  EXPECT_EQ(SecondsToMicroseconds(kExposureMaxS), kExposureMax);
  EXPECT_EQ(SecondsToMicroseconds(0.0299996), std::chrono::microseconds{30000});
  EXPECT_EQ(SecondsToMicroseconds(0.0299994), std::chrono::microseconds{29999});
  EXPECT_EQ(DecibelsToMillidecibels(kGainMinDb), kGainMinMdb);
  EXPECT_EQ(DecibelsToMillidecibels(1.5), kAutoGainMaxMdb);
  EXPECT_EQ(DecibelsToMillidecibels(1.5006), 1501);
  EXPECT_EQ(DecibelsToMillidecibels(1.5004), 1500);
  EXPECT_EQ(DecibelsToMillidecibels(kGainMaxDb), kGainMaxMdb);
}

TEST(ZedParametersTest, DeclaredParametersDefaultToCameraSettingsDefaults) {
  const ScopedRos ros;
  rclcpp::Node node("zed_parameters_test", QuietNodeOptions());

  DeclareAdapterParameters(node);

  EXPECT_EQ(ReadCameraSettings(node), CameraSettings{});
}

TEST(ZedParametersTest, ReadCameraSettingsMapsEveryParameterToItsField) {
  const ScopedRos ros;
  rclcpp::Node node("zed_parameters_test", QuietNodeOptions());
  DeclareAdapterParameters(node);

  // Distinct values (including opposite booleans) so any swapped field shows.
  const SetParametersResult result = node.set_parameters_atomically({
      rclcpp::Parameter("auto_exposure", false),
      rclcpp::Parameter("exposure", 0.012),
      rclcpp::Parameter("gain", 2.5),
      rclcpp::Parameter("fps", 60.0),
      rclcpp::Parameter("exposure_compensation", 61),
      rclcpp::Parameter("ae_antibanding", 3),
      rclcpp::Parameter("auto_white_balance", true),
      rclcpp::Parameter("white_balance", 5200),
      rclcpp::Parameter("gamma", 5),
      rclcpp::Parameter("saturation", 6),
      rclcpp::Parameter("sharpness", 7),
      rclcpp::Parameter("denoising", 80),
  });
  ASSERT_TRUE(result.successful) << result.reason;

  const CameraSettings settings = ReadCameraSettings(node);
  EXPECT_FALSE(settings.auto_exposure);
  EXPECT_EQ(settings.exposure, std::chrono::microseconds{12000});
  EXPECT_EQ(settings.gain_mdb, 2500);
  EXPECT_EQ(settings.fps, 60);
  EXPECT_EQ(settings.exposure_compensation, 61);
  EXPECT_EQ(settings.ae_antibanding, 3);
  EXPECT_TRUE(settings.auto_white_balance);
  EXPECT_EQ(settings.white_balance_100k, 52);
  EXPECT_EQ(settings.gamma, 5);
  EXPECT_EQ(settings.saturation, 6);
  EXPECT_EQ(settings.sharpness, 7);
  EXPECT_EQ(settings.denoising, 80);

  const SetParametersResult flipped = node.set_parameters_atomically({
      rclcpp::Parameter("auto_exposure", true),
      rclcpp::Parameter("auto_white_balance", false),
  });
  ASSERT_TRUE(flipped.successful) << flipped.reason;
  const CameraSettings inverted = ReadCameraSettings(node);
  EXPECT_TRUE(inverted.auto_exposure);
  EXPECT_FALSE(inverted.auto_white_balance);
}

TEST(ZedParametersTest, DeclaredRangesRejectOutOfRangeValues) {
  const ScopedRos ros;
  rclcpp::Node node("zed_parameters_test", QuietNodeOptions());
  DeclareAdapterParameters(node);

  EXPECT_FALSE(
      node.set_parameter(rclcpp::Parameter("exposure", 0.05)).successful);
  EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("gain", 0.5)).successful);
  EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("gamma", 10)).successful);
  EXPECT_FALSE(
      node.set_parameter(rclcpp::Parameter("white_balance", 4250)).successful);
  EXPECT_TRUE(
      node.set_parameter(rclcpp::Parameter("white_balance", 4300)).successful);
}

TEST(ZedParametersTest, ValidateCameraParametersChecksFpsAndFiniteness) {
  EXPECT_TRUE(
      ValidateCameraParameters({rclcpp::Parameter("fps", kFps15)}).successful);
  EXPECT_TRUE(
      ValidateCameraParameters({rclcpp::Parameter("fps", kFps30)}).successful);
  EXPECT_TRUE(
      ValidateCameraParameters({rclcpp::Parameter("fps", kFps60)}).successful);
  EXPECT_FALSE(
      ValidateCameraParameters({rclcpp::Parameter("fps", 45.0)}).successful);
  EXPECT_FALSE(
      ValidateCameraParameters({rclcpp::Parameter("fps", 10.0)}).successful);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(
      ValidateCameraParameters({rclcpp::Parameter("fps", nan)}).successful);
  EXPECT_FALSE(ValidateCameraParameters({rclcpp::Parameter("exposure", nan)})
                   .successful);
  EXPECT_FALSE(ValidateCameraParameters({rclcpp::Parameter("gain", infinity)})
                   .successful);
  EXPECT_TRUE(ValidateCameraParameters({rclcpp::Parameter("exposure", 0.015),
                                        rclcpp::Parameter("gain", 2.5)})
                  .successful);
}

TEST(ZedParametersTest, ValidateCameraParametersChecksEveryParameterOfABatch) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(
      ValidateCameraParameters({rclcpp::Parameter("auto_exposure", false),
                                rclcpp::Parameter("fps", kFps30),
                                rclcpp::Parameter("exposure", 0.015),
                                rclcpp::Parameter("gain", infinity)})
          .successful);
  EXPECT_FALSE(ValidateCameraParameters({rclcpp::Parameter("gain", 2.5),
                                         rclcpp::Parameter("exposure", nan)})
                   .successful);
  EXPECT_FALSE(ValidateCameraParameters({rclcpp::Parameter("denoising", 80),
                                         rclcpp::Parameter("fps", 45.0)})
                   .successful);
}

TEST(ZedParametersTest, ValidateCameraParametersAcceptsIntegersAndBooleans) {
  EXPECT_TRUE(
      ValidateCameraParameters({rclcpp::Parameter("auto_exposure", false),
                                rclcpp::Parameter("denoising", 80),
                                rclcpp::Parameter("white_balance", 5200)})
          .successful);
}

TEST(ZedParametersTest, HasParameterFindsByName) {
  const std::vector<rclcpp::Parameter> parameters = {
      rclcpp::Parameter("fps", kFps60),
      rclcpp::Parameter("denoising", 80),
  };
  EXPECT_TRUE(HasParameter(parameters, "fps"));
  EXPECT_TRUE(HasParameter(parameters, "denoising"));
  EXPECT_FALSE(HasParameter(parameters, "gain"));
}

TEST(ZedParametersTest, StereoAutoRangeStateFlipsOnlyOnManualToAuto) {
  StereoAutoRangeState state;
  EXPECT_EQ(state.bound(), AutoRangeBound::kFull);
  // Automatic to automatic does not flip.
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kFull);
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kFull);
  // Neither does automatic to manual, nor manual to manual.
  EXPECT_EQ(state.SetAutoExposure(false), AutoRangeBound::kFull);
  EXPECT_EQ(state.SetAutoExposure(false), AutoRangeBound::kFull);
  // Manual to automatic flips, once.
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kTrimmed);
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kTrimmed);
  // The next manual to automatic transition flips back.
  EXPECT_EQ(state.SetAutoExposure(false), AutoRangeBound::kTrimmed);
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kFull);
  EXPECT_EQ(state.bound(), AutoRangeBound::kFull);
}

TEST(ZedParametersTest, StereoAutoRangeStateResetSetsTheModeWithoutFlipping) {
  StereoAutoRangeState state;
  state.ResetAutoExposure(false);
  EXPECT_EQ(state.bound(), AutoRangeBound::kFull);
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kTrimmed);

  // Back in manual mode, a reset to automatic records the mode without the
  // flip that SetAutoExposure() would make.
  EXPECT_EQ(state.SetAutoExposure(false), AutoRangeBound::kTrimmed);
  state.ResetAutoExposure(true);
  EXPECT_EQ(state.bound(), AutoRangeBound::kTrimmed);
  EXPECT_EQ(state.SetAutoExposure(true), AutoRangeBound::kTrimmed);
}

TEST(ZedParametersTest, StereoVideoParametersInAutomaticMode) {
  CameraSettings settings;
  settings.exposure_compensation = 61;
  settings.ae_antibanding = 3;
  settings.gamma = 5;
  settings.saturation = 6;
  settings.sharpness = 7;
  settings.denoising = 70;

  const ParameterMap untrimmed = ToMap(BuildWrapperVideoParameters(
      StereoCamera(), settings, AutoRangeBound::kFull));
  EXPECT_EQ(untrimmed.count("video.auto_exposure_gain"), 0u);
  EXPECT_EQ(untrimmed.at("video.auto_exposure_time_range_min").get<int64_t>(),
            kExposureMin.count());
  EXPECT_EQ(untrimmed.at("video.auto_exposure_time_range_max").get<int64_t>(),
            kExposureMax.count());
  EXPECT_EQ(untrimmed.at("video.auto_analog_gain_range_min").get<int64_t>(),
            kGainMinMdb);
  EXPECT_EQ(untrimmed.at("video.auto_analog_gain_range_max").get<int64_t>(),
            kAutoGainMaxMdb);
  EXPECT_EQ(untrimmed.at("video.auto_digital_gain_range_min").get<int64_t>(),
            kManualDigitalGain);
  EXPECT_EQ(untrimmed.at("video.auto_digital_gain_range_max").get<int64_t>(),
            kManualDigitalGain);
  EXPECT_EQ(untrimmed.at("video.exposure_compensation").get<int64_t>(), 61);
  EXPECT_EQ(untrimmed.at("video.ae_antibanding").get<int64_t>(), 3);
  EXPECT_TRUE(untrimmed.at("video.auto_whitebalance").get<bool>());
  EXPECT_EQ(untrimmed.count("video.whitebalance_temperature"), 0u);
  EXPECT_EQ(untrimmed.at("video.gamma").get<int64_t>(), 5);
  EXPECT_EQ(untrimmed.at("video.saturation").get<int64_t>(), 6);
  EXPECT_EQ(untrimmed.at("video.sharpness").get<int64_t>(), 7);
  EXPECT_EQ(untrimmed.at("video.denoising").get<int64_t>(), 70);
}

TEST(ZedParametersTest, StereoVideoParametersTrimTheAutomaticRanges) {
  const ParameterMap trimmed = ToMap(BuildWrapperVideoParameters(
      StereoCamera(), CameraSettings{}, AutoRangeBound::kTrimmed));
  EXPECT_EQ(trimmed.at("video.auto_exposure_time_range_min").get<int64_t>(),
            kExposureMin.count());
  EXPECT_EQ(trimmed.at("video.auto_exposure_time_range_max").get<int64_t>(),
            kExposureMax.count() - 1);
  EXPECT_EQ(trimmed.at("video.auto_analog_gain_range_min").get<int64_t>(),
            kGainMinMdb);
  EXPECT_EQ(trimmed.at("video.auto_analog_gain_range_max").get<int64_t>(),
            kAutoGainMaxMdb - 1);
}

TEST(ZedParametersTest, StereoVideoParametersInManualMode) {
  CameraSettings settings;
  settings.auto_exposure = false;
  settings.exposure = std::chrono::microseconds{12345};
  settings.gain_mdb = 4500;
  settings.auto_white_balance = false;
  settings.white_balance_100k = 52;

  // Trimming applies to the automatic ranges only.
  const ParameterMap manual = ToMap(BuildWrapperVideoParameters(
      StereoCamera(), settings, AutoRangeBound::kTrimmed));
  EXPECT_EQ(manual.at("video.auto_exposure_time_range_min").get<int64_t>(),
            12345);
  EXPECT_EQ(manual.at("video.auto_exposure_time_range_max").get<int64_t>(),
            12345);
  EXPECT_EQ(manual.at("video.auto_analog_gain_range_min").get<int64_t>(), 4500);
  EXPECT_EQ(manual.at("video.auto_analog_gain_range_max").get<int64_t>(), 4500);
  EXPECT_FALSE(manual.at("video.auto_whitebalance").get<bool>());
  EXPECT_EQ(manual.at("video.whitebalance_temperature").get<int64_t>(), 52);
}

TEST(ZedParametersTest, MonoVideoParametersInAutomaticMode) {
  CameraSettings settings;
  settings.denoising = 65;

  const ParameterMap automatic =
      ToMap(BuildWrapperVideoParameters(MonoCamera(), settings));
  EXPECT_TRUE(automatic.at("video.auto_exposure").get<bool>());
  EXPECT_EQ(automatic.count("video.exposure_time"), 0u);
  EXPECT_EQ(automatic.at("video.auto_exposure_time_range_min").get<int64_t>(),
            kExposureMin.count());
  EXPECT_EQ(automatic.at("video.auto_exposure_time_range_max").get<int64_t>(),
            kExposureMax.count());
  EXPECT_TRUE(automatic.at("video.auto_analog_gain").get<bool>());
  EXPECT_EQ(automatic.count("video.analog_gain"), 0u);
  EXPECT_EQ(automatic.at("video.auto_analog_gain_range_min").get<int64_t>(),
            kGainMinMdb);
  EXPECT_EQ(automatic.at("video.auto_analog_gain_range_max").get<int64_t>(),
            kAutoGainMaxMdb);
  EXPECT_FALSE(automatic.at("video.auto_digital_gain").get<bool>());
  EXPECT_EQ(automatic.at("video.digital_gain").get<int64_t>(),
            kManualDigitalGain);
  EXPECT_EQ(automatic.at("video.auto_digital_gain_range_min").get<int64_t>(),
            kManualDigitalGain);
  EXPECT_EQ(automatic.at("video.auto_digital_gain_range_max").get<int64_t>(),
            kManualDigitalGain);
  EXPECT_TRUE(automatic.at("video.auto_whitebalance").get<bool>());
  EXPECT_EQ(automatic.count("video.whitebalance_temperature"), 0u);
  EXPECT_EQ(automatic.at("video.denoising").get<int64_t>(), 65);
}

TEST(ZedParametersTest, MonoVideoParametersInManualMode) {
  CameraSettings settings;
  settings.auto_exposure = false;
  settings.exposure = std::chrono::microseconds{8000};
  settings.gain_mdb = 3000;
  settings.auto_white_balance = false;
  settings.white_balance_100k = 48;

  const ParameterMap manual =
      ToMap(BuildWrapperVideoParameters(MonoCamera(), settings));
  EXPECT_FALSE(manual.at("video.auto_exposure").get<bool>());
  EXPECT_EQ(manual.at("video.exposure_time").get<int64_t>(), 8000);
  EXPECT_FALSE(manual.at("video.auto_analog_gain").get<bool>());
  EXPECT_EQ(manual.at("video.analog_gain").get<int64_t>(), 3000);
  EXPECT_FALSE(manual.at("video.auto_whitebalance").get<bool>());
  EXPECT_EQ(manual.at("video.whitebalance_temperature").get<int64_t>(), 48);
}

TEST(ZedParametersTest, DiffWrapperParametersFiltersUnchangedValues) {
  const std::vector<rclcpp::Parameter> desired = {
      rclcpp::Parameter("video.gamma", 8),
      rclcpp::Parameter("video.saturation", 6),
      rclcpp::Parameter("video.denoising", 50),
  };
  const ParameterMap current = {
      {"video.gamma", rclcpp::ParameterValue(8)},
      {"video.saturation", rclcpp::ParameterValue(4)},
      {"video.denoising", rclcpp::ParameterValue(50)},
  };

  const std::vector<rclcpp::Parameter> changes = DiffWrapperParameters(
      desired,
      [&current](const std::string& name) { return current.at(name); });

  ASSERT_EQ(changes.size(), 1u);
  EXPECT_EQ(changes[0].get_name(), "video.saturation");
  EXPECT_EQ(changes[0].as_int(), 6);
}

TEST(ZedParametersTest, DiffWrapperParametersKeepsTheRangesOfFlagsTurnedOn) {
  // A mono wrapper that was switched to manual and has not applied it yet:
  // both automatic flags read false, while the range parameters still show
  // the automatic ranges.
  ParameterMap current =
      ToMap(BuildWrapperVideoParameters(MonoCamera(), CameraSettings{}));
  current["video.auto_exposure"] = rclcpp::ParameterValue(false);
  current["video.auto_analog_gain"] = rclcpp::ParameterValue(false);

  const std::vector<rclcpp::Parameter> changes = DiffWrapperParameters(
      BuildWrapperVideoParameters(MonoCamera(), CameraSettings{}),
      [&current](const std::string& name) { return current.at(name); });

  EXPECT_EQ(Names(changes), (std::vector<std::string>{
                                "video.auto_exposure",
                                "video.auto_exposure_time_range_min",
                                "video.auto_exposure_time_range_max",
                                "video.auto_analog_gain",
                                "video.auto_analog_gain_range_min",
                                "video.auto_analog_gain_range_max",
                            }));
}

TEST(ZedParametersTest, DiffWrapperParametersKeepsRangesOnlyForAFlagTurnedOn) {
  ParameterMap current =
      ToMap(BuildWrapperVideoParameters(MonoCamera(), CameraSettings{}));
  current["video.auto_analog_gain"] = rclcpp::ParameterValue(false);

  const std::vector<rclcpp::Parameter> changes = DiffWrapperParameters(
      BuildWrapperVideoParameters(MonoCamera(), CameraSettings{}),
      [&current](const std::string& name) { return current.at(name); });

  EXPECT_EQ(Names(changes), (std::vector<std::string>{
                                "video.auto_analog_gain",
                                "video.auto_analog_gain_range_min",
                                "video.auto_analog_gain_range_max",
                            }));
}

TEST(ZedParametersTest, DiffWrapperParametersDropsTheRangesOfMonoFlagsLeftOn) {
  const ParameterMap current =
      ToMap(BuildWrapperVideoParameters(MonoCamera(), CameraSettings{}));
  CameraSettings settings;
  settings.gamma = 5;

  const std::vector<rclcpp::Parameter> changes = DiffWrapperParameters(
      BuildWrapperVideoParameters(MonoCamera(), settings),
      [&current](const std::string& name) { return current.at(name); });

  EXPECT_EQ(Names(changes), (std::vector<std::string>{"video.gamma"}));
}

TEST(ZedParametersTest, BuildWrapperOptionsForAStereoCamera) {
  CameraSettings settings;
  settings.fps = 60;
  settings.denoising = 33;

  const rclcpp::NodeOptions options =
      BuildWrapperOptions(StereoCamera(), settings);

  EXPECT_TRUE(options.use_intra_process_comms());
  EXPECT_EQ(options.arguments(),
            (std::vector<std::string>{"--ros-args", "-r",
                                      "__ns:=/zed/camera_92232809", "-r",
                                      "__node:=zed_node"}));
  const ParameterMap overrides = ToMap(options.parameter_overrides());
  EXPECT_EQ(overrides.at("general.camera_model").get<std::string>(),
            "zedxnano");
  EXPECT_EQ(overrides.at("general.camera_name").get<std::string>(),
            "zed_92232809");
  EXPECT_EQ(overrides.at("general.serial_number").get<int64_t>(), 92232809);
  EXPECT_EQ(overrides.at("general.grab_resolution").get<std::string>(),
            "HD1200");
  EXPECT_EQ(overrides.at("general.pub_resolution").get<std::string>(),
            "NATIVE");
  EXPECT_EQ(overrides.at(std::string(kWrapperFrameRate)).get<int64_t>(), 60);
  EXPECT_FALSE(overrides.at("general.self_calib").get<bool>());
  EXPECT_DOUBLE_EQ(overrides.at("general.pub_frame_rate").get<double>(), 0.0);
  EXPECT_FALSE(overrides.at("general.publish_status").get<bool>());
  EXPECT_FALSE(overrides.at("sensors.publish_imu").get<bool>());
  EXPECT_TRUE(overrides.at("video.publish_raw").get<bool>());
  EXPECT_TRUE(overrides.at("video.enable_24bit_output").get<bool>());
  EXPECT_TRUE(overrides.at("video.publish_left_right").get<bool>());
  EXPECT_FALSE(overrides.at("video.publish_rgb").get<bool>());
  EXPECT_EQ(overrides.at("depth.depth_mode").get<std::string>(), "NONE");
  EXPECT_FALSE(overrides.at("depth.publish_depth_map").get<bool>());
  EXPECT_FALSE(overrides.at("depth.publish_point_cloud").get<bool>());
  EXPECT_FALSE(overrides.at("pos_tracking.pos_tracking_enabled").get<bool>());
  EXPECT_FALSE(overrides.at("stream_server.stream_enabled").get<bool>());
  EXPECT_EQ(overrides.at("stream_server.codec").get<std::string>(),
            kStreamServerCodec);
  EXPECT_EQ(overrides.at("stream_server.port").get<int64_t>(),
            kStreamServerBasePort);
  EXPECT_EQ(overrides.at("stream_server.bitrate").get<int64_t>(),
            kStreamServerBitrateKbps);
  EXPECT_EQ(overrides.at("stream_server.chunk_size").get<int64_t>(),
            kStreamServerChunkSizeBytes);
  EXPECT_EQ(overrides.at("stream_server.gop_size").get<int64_t>(),
            kStreamServerGopSize);
  EXPECT_FALSE(overrides.at("stream_server.adaptative_bitrate").get<bool>());
  EXPECT_EQ(overrides.at("video.denoising").get<int64_t>(), 33);
  // The stereo wrapper has no video.auto_exposure switch of its own.
  EXPECT_EQ(overrides.count("video.auto_exposure"), 0u);
  EXPECT_EQ(overrides.at("video.auto_exposure_time_range_max").get<int64_t>(),
            kExposureMax.count());
}

TEST(ZedParametersTest, BuildWrapperOptionsPassesTheTrimFlagOn) {
  const rclcpp::NodeOptions options = BuildWrapperOptions(
      StereoCamera(), CameraSettings{}, AutoRangeBound::kTrimmed);

  const ParameterMap overrides = ToMap(options.parameter_overrides());
  EXPECT_EQ(overrides.at("video.auto_exposure_time_range_max").get<int64_t>(),
            kExposureMax.count() - 1);
  EXPECT_EQ(overrides.at("video.auto_analog_gain_range_max").get<int64_t>(),
            kAutoGainMaxMdb - 1);
}

TEST(ZedParametersTest, BuildWrapperOptionsForAMonoCamera) {
  CameraSettings settings;
  settings.denoising = 33;

  const rclcpp::NodeOptions options =
      BuildWrapperOptions(MonoCamera(), settings);

  EXPECT_EQ(options.arguments(),
            (std::vector<std::string>{"--ros-args", "-r",
                                      "__ns:=/zed/camera_301985430", "-r",
                                      "__node:=zed_node"}));
  const ParameterMap overrides = ToMap(options.parameter_overrides());
  EXPECT_EQ(overrides.at("general.camera_model").get<std::string>(),
            "zedxonegs");
  EXPECT_EQ(overrides.at("general.camera_name").get<std::string>(),
            "zed_301985430");
  EXPECT_EQ(overrides.at("general.serial_number").get<int64_t>(), 301985430);
  EXPECT_EQ(overrides.at("general.grab_resolution").get<std::string>(),
            "HD1200");
  EXPECT_EQ(overrides.at("general.pub_resolution").get<std::string>(),
            "NATIVE");
  EXPECT_FALSE(overrides.at("general.publish_status").get<bool>());
  EXPECT_FALSE(overrides.at("sensors.publish_imu").get<bool>());
  EXPECT_TRUE(overrides.at("video.publish_raw").get<bool>());
  EXPECT_TRUE(overrides.at("video.enable_24bit_output").get<bool>());
  // The stereo-only overrides are left out.
  EXPECT_EQ(overrides.count("general.self_calib"), 0u);
  EXPECT_EQ(overrides.count("general.pub_frame_rate"), 0u);
  EXPECT_EQ(overrides.count("video.publish_left_right"), 0u);
  EXPECT_EQ(overrides.count("video.publish_rgb"), 0u);
  EXPECT_EQ(overrides.count("depth.depth_mode"), 0u);
  EXPECT_EQ(overrides.count("depth.publish_depth_map"), 0u);
  EXPECT_EQ(overrides.count("depth.publish_point_cloud"), 0u);
  EXPECT_EQ(overrides.count("pos_tracking.pos_tracking_enabled"), 0u);
  EXPECT_FALSE(overrides.at("stream_server.stream_enabled").get<bool>());
  EXPECT_EQ(overrides.at("stream_server.codec").get<std::string>(),
            kStreamServerCodec);
  EXPECT_EQ(overrides.at("stream_server.port").get<int64_t>(),
            kStreamServerBasePort);
  EXPECT_EQ(overrides.at("stream_server.bitrate").get<int64_t>(),
            kStreamServerBitrateKbps);
  EXPECT_EQ(overrides.at("stream_server.chunk_size").get<int64_t>(),
            kStreamServerChunkSizeBytes);
  EXPECT_EQ(overrides.at("stream_server.gop_size").get<int64_t>(),
            kStreamServerGopSize);
  EXPECT_FALSE(overrides.at("stream_server.adaptative_bitrate").get<bool>());
  EXPECT_EQ(overrides.at("video.denoising").get<int64_t>(), 33);
  // The mono form of the exposure settings, with the automatic gain cap.
  EXPECT_TRUE(overrides.at("video.auto_exposure").get<bool>());
  EXPECT_TRUE(overrides.at("video.auto_analog_gain").get<bool>());
  EXPECT_EQ(overrides.at("video.auto_analog_gain_range_max").get<int64_t>(),
            kAutoGainMaxMdb);
}

TEST(ZedParametersTest, BuildWrapperOptionsPassesExplicitStreamPort) {
  const rclcpp::NodeOptions stereo_options = BuildWrapperOptions(
      StereoCamera(), CameraSettings{}, AutoRangeBound::kFull, 30004);
  EXPECT_EQ(ToMap(stereo_options.parameter_overrides())
                .at("stream_server.port")
                .get<int64_t>(),
            30004);
  const rclcpp::NodeOptions mono_options = BuildWrapperOptions(
      MonoCamera(), CameraSettings{}, AutoRangeBound::kFull, 30006);
  EXPECT_EQ(ToMap(mono_options.parameter_overrides())
                .at("stream_server.port")
                .get<int64_t>(),
            30006);
}

TEST(ZedParametersTest, AssignStreamPortsOrdersDeterministically) {
  EXPECT_TRUE(AssignStreamPorts({}).empty());

  const std::vector<DiscoveredCamera> cameras = {
      {.serial_number = 98549318, .model = CameraModel::kZedXNano},
      {.serial_number = 301985430, .model = CameraModel::kZedXOneGs},
      {.serial_number = 91808473, .model = CameraModel::kZedXMini},
      {.serial_number = 98549318, .model = CameraModel::kZedXNano},
      {.serial_number = 99999999, .model = CameraModel::kUnsupported},
      {.serial_number = 92950336, .model = CameraModel::kZedX},
  };
  const std::map<uint32_t, int> ports = AssignStreamPorts(cameras);
  EXPECT_EQ(ports, (std::map<uint32_t, int>{
                       {91808473, 30000},
                       {92950336, 30002},
                       {98549318, 30004},
                       {301985430, 30006},
                   }));
}

}  // namespace
}  // namespace flowstate_zed
