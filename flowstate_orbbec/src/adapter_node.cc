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

#include "flowstate_orbbec/adapter_node.h"

#include <chrono>
#include <csignal>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>

#include "absl/cleanup/cleanup.h"
#include "absl/status/statusor.h"
#include "absl/strings/str_format.h"
#include "absl/synchronization/mutex.h"
#include "flowstate_orbbec/spawner_node.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "snapshot_interfaces/msg/image_snapshot.hpp"
#include "std_srvs/srv/empty.hpp"

namespace flowstate_orbbec {

constexpr std::string_view kOrbbecNodeName = "orbbec_camera_node";
constexpr std::string_view kOrbbecNodeNamespacePrefix = "orbbec/camera_";
constexpr absl::Duration kImageDeadline = absl::Seconds(1);

namespace {

bool HasValidIntrinsics(const sensor_msgs::msg::CameraInfo& info) {
  return info.k[0] > 0.0 && info.k[4] > 0.0;
}

// OBCameraNodeDriver::init() installs custom non-async-signal-safe crash
// handlers that allocate heap memory before calling _exit(). When SIGABRT is
// raised by glibc heap corruption while the malloc arena lock is held, that
// handler deadlocks permanently instead of terminating the container. Restore
// default signal handling so fatal crashes exit cleanly and allow Kubernetes
// to restart the pod.
void RestoreDefaultSignalHandlers() {
  std::signal(SIGABRT, SIG_DFL);
  std::signal(SIGSEGV, SIG_DFL);
  std::signal(SIGFPE, SIG_DFL);
  std::signal(SIGILL, SIG_DFL);
}

}  // namespace

AdapterNode::AdapterNode(const std::string& serial,
                         const std::vector<std::string>& locators)
    : flowstate_common::BaseAdapterNode(
          serial, locators, "orbbec",
          rclcpp::NodeOptions().use_intra_process_comms(true)) {
  InitializeParameters();
  subscription_cb_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  software_trigger_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/send_software_trigger", serial_));

  const absl::Status create_status = CreateOrbbecNode();
  if (!create_status.ok()) {
    throw std::runtime_error(std::string(create_status.message()));
  }

  try {
    // Create a TF Listener, which will be used to query extrinsics
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = subscription_cb_group_;

    SubscribeToCameraInfos(sub_options);
    SubscribeToImages(sub_options);

    // Create Flowstate services
    CreateFlowstateServices();

    // Start background executor thread
    StartExecutorThread();
  } catch (...) {
    SpawnerNode::ScopedResetGuard reset_guard;
    absl::MutexLock lock(&orbbec_mutex_);
    DestroyOrbbecNode();
    throw;
  }
}

void AdapterNode::SubscribeToCameraInfos(
    const rclcpp::SubscriptionOptions& sub_options) {
  auto subscribe_info =
      [this, &sub_options](
          const std::string& stream_name,
          std::unique_ptr<sensor_msgs::msg::CameraInfo>* target_info,
          rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr*
              target_sub) {
        auto warned_invalid = std::make_shared<bool>(false);
        *target_sub = create_subscription<sensor_msgs::msg::CameraInfo>(
            absl::StrFormat("orbbec/camera_%s/%s/camera_info", serial_,
                            stream_name),
            2,
            [this, stream_name, target_info, target_sub,
             warned_invalid](sensor_msgs::msg::CameraInfo::UniquePtr msg) {
              if (!HasValidIntrinsics(*msg)) {
                if (!*warned_invalid) {
                  *warned_invalid = true;
                  RCLCPP_WARN(
                      this->get_logger(),
                      "Ignoring %s CameraInfo with invalid intrinsics "
                      "(fx=%.3f, fy=%.3f); waiting for calibrated CameraInfo",
                      stream_name.c_str(), msg->k[0], msg->k[4]);
                }
                return;
              }
              absl::MutexLock lock(&this->mutex_);
              *target_info = std::move(msg);
              target_sub->reset();
            },
            sub_options);
      };

  // Subscribe to camera infos (only latch once valid intrinsics arrive so
  // zeroed startup frames do not permanently drop calibration downstream).
  subscribe_info("color", &color_camera_info_, &color_info_sub_);
  subscribe_info("left_ir", &left_ir_camera_info_, &left_ir_info_sub_);
  subscribe_info("right_ir", &right_ir_camera_info_, &right_ir_info_sub_);
  subscribe_info("depth", &depth_camera_info_, &depth_info_sub_);
}

void AdapterNode::SubscribeToImages(
    const rclcpp::SubscriptionOptions& sub_options) {
  auto subscribe_image =
      [this, &sub_options](
          const std::string& topic, rclcpp::Time* t_last_image,
          std::unique_ptr<sensor_msgs::msg::Image>* target_image,
          uint64_t* frame_count) {
        return create_subscription<sensor_msgs::msg::Image>(
            topic, 5,
            [this, t_last_image, target_image,
             frame_count](sensor_msgs::msg::Image::UniquePtr msg) {
              {
                absl::MutexLock timeout_lock(&this->timeout_mutex_);
                *t_last_image = this->get_clock()->now();
              }
              absl::MutexLock lock(&this->mutex_);
              *target_image = std::move(msg);
              (*frame_count)++;
            },
            sub_options);
      };

  color_image_sub_ = subscribe_image(ColorImageTopic(), &t_last_color_image_,
                                     &color_image_, &color_frame_count_);
  left_ir_image_sub_ = subscribe_image(LeftIrImageTopic(),
                                       &t_last_left_ir_image_, &left_ir_image_,
                                       &left_ir_frame_count_);
  right_ir_image_sub_ = subscribe_image(
      RightIrImageTopic(), &t_last_right_ir_image_, &right_ir_image_,
      &right_ir_frame_count_);
  depth_image_sub_ = subscribe_image(DepthImageTopic(), &t_last_depth_image_,
                                     &depth_image_, &depth_frame_count_);
}

AdapterNode::~AdapterNode() {
  RCLCPP_INFO(get_logger(), "AdapterNode dtor");
  StopMainExecutor();
  SpawnerNode::ScopedResetGuard reset_guard;
  absl::MutexLock lock(&orbbec_mutex_);
  DestroyOrbbecNode();
}

std::string AdapterNode::ColorImageTopic() const {
  return absl::StrFormat("/orbbec/camera_%s/color/image_raw", serial_);
}

std::string AdapterNode::LeftIrImageTopic() const {
  return absl::StrFormat("/orbbec/camera_%s/left_ir/image_raw", serial_);
}

std::string AdapterNode::RightIrImageTopic() const {
  return absl::StrFormat("/orbbec/camera_%s/right_ir/image_raw", serial_);
}

std::string AdapterNode::DepthImageTopic() const {
  return absl::StrFormat("/orbbec/camera_%s/depth/image_raw", serial_);
}

void AdapterNode::InitializeParameters() {
  set_auto_exposure_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/set_color_auto_exposure", serial_));
  set_exposure_client_ = create_client<orbbec_camera_msgs::srv::SetInt32>(
      absl::StrFormat("/orbbec/camera_%s/set_color_exposure", serial_));

  set_auto_white_balance_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/set_auto_white_balance", serial_));
  set_white_balance_client_ = create_client<orbbec_camera_msgs::srv::SetInt32>(
      absl::StrFormat("/orbbec/camera_%s/set_white_balance", serial_));
  set_laser_enable_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/set_laser_enable", serial_));

  set_gain_client_ = create_client<orbbec_camera_msgs::srv::SetInt32>(
      absl::StrFormat("/orbbec/camera_%s/set_color_gain", serial_));

  toggle_color_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/toggle_color", serial_));
  toggle_depth_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/toggle_depth", serial_));
  toggle_left_ir_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/toggle_left_ir", serial_));
  toggle_right_ir_client_ = create_client<std_srvs::srv::SetBool>(
      absl::StrFormat("/orbbec/camera_%s/toggle_right_ir", serial_));

  pre_set_parameters_callback_handle_ =
      add_pre_set_parameters_callback(std::bind(
          &AdapterNode::PreSetParametersCallback, this, std::placeholders::_1));
  on_set_parameters_callback_handle_ = add_on_set_parameters_callback(std::bind(
      &AdapterNode::SetParametersCallback, this, std::placeholders::_1));
  post_set_parameters_callback_handle_ = add_post_set_parameters_callback(
      std::bind(&AdapterNode::PostSetParametersCallback, this,
                std::placeholders::_1));

  rcl_interfaces::msg::FloatingPointRange fps_range;
  fps_range.from_value = 5.0;
  fps_range.to_value = 30.0;
  fps_range.step = 5.0;
  rcl_interfaces::msg::ParameterDescriptor fps_descriptor;
  fps_descriptor.name = "fps";
  fps_descriptor.type = rclcpp::ParameterType::PARAMETER_DOUBLE;
  fps_descriptor.description = "FPS (framerate)";
  fps_descriptor.read_only = false;
  fps_descriptor.floating_point_range.push_back(fps_range);
  declare_parameter("fps", 10.0, fps_descriptor);

  rcl_interfaces::msg::ParameterDescriptor enable_rgb_descriptor;
  enable_rgb_descriptor.name = "enable_rgb";
  enable_rgb_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  enable_rgb_descriptor.description = "Stream the RGB sensor.";
  enable_rgb_descriptor.read_only = false;
  declare_parameter("enable_rgb", true, enable_rgb_descriptor);

  rcl_interfaces::msg::ParameterDescriptor enable_left_ir_descriptor;
  enable_left_ir_descriptor.name = "enable_left_ir";
  enable_left_ir_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  enable_left_ir_descriptor.description = "Stream the left IR sensor.";
  enable_left_ir_descriptor.read_only = false;
  declare_parameter("enable_left_ir", true, enable_left_ir_descriptor);

  rcl_interfaces::msg::ParameterDescriptor enable_right_ir_descriptor;
  enable_right_ir_descriptor.name = "enable_right_ir";
  enable_right_ir_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  enable_right_ir_descriptor.description = "Stream the right IR sensor.";
  enable_right_ir_descriptor.read_only = false;
  declare_parameter("enable_right_ir", true, enable_right_ir_descriptor);

  rcl_interfaces::msg::ParameterDescriptor enable_depth_descriptor;
  enable_depth_descriptor.name = "enable_depth";
  enable_depth_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  enable_depth_descriptor.description = "Stream the depth sensor.";
  enable_depth_descriptor.read_only = false;
  declare_parameter("enable_depth", true, enable_depth_descriptor);

  rcl_interfaces::msg::ParameterDescriptor auto_exposure_descriptor;
  auto_exposure_descriptor.name = "auto_exposure";
  auto_exposure_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  auto_exposure_descriptor.description = "Toggle auto_exposure.";
  auto_exposure_descriptor.read_only = false;
  declare_parameter("auto_exposure", true, auto_exposure_descriptor);

  rcl_interfaces::msg::ParameterDescriptor enable_laser_descriptor;
  enable_laser_descriptor.name = "enable_laser";
  enable_laser_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  enable_laser_descriptor.description = "Toggle laser dot projector.";
  enable_laser_descriptor.read_only = false;
  declare_parameter("enable_laser", true, enable_laser_descriptor);

  rcl_interfaces::msg::FloatingPointRange exposure_range;
  exposure_range.from_value = 0.0001;
  exposure_range.to_value = 0.1;
  exposure_range.step = 0.0001;
  rcl_interfaces::msg::ParameterDescriptor exposure_descriptor;
  exposure_descriptor.name = "exposure";
  exposure_descriptor.type = rclcpp::ParameterType::PARAMETER_DOUBLE;
  exposure_descriptor.description = "Exposure time in seconds.";
  exposure_descriptor.read_only = false;
  exposure_descriptor.floating_point_range.push_back(exposure_range);
  declare_parameter("exposure", 0.01, exposure_descriptor);

  rcl_interfaces::msg::ParameterDescriptor auto_white_balance_descriptor;
  auto_white_balance_descriptor.name = "auto_white_balance";
  auto_white_balance_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  auto_white_balance_descriptor.description = "Toggle auto_white_balance.";
  auto_white_balance_descriptor.read_only = false;
  declare_parameter("auto_white_balance", true, auto_white_balance_descriptor);

  rcl_interfaces::msg::IntegerRange white_balance_range;
  white_balance_range.from_value = 2800;
  white_balance_range.to_value = 6500;
  white_balance_range.step = 1;
  rcl_interfaces::msg::ParameterDescriptor white_balance_descriptor;
  white_balance_descriptor.name = "white_balance";
  white_balance_descriptor.type = rclcpp::ParameterType::PARAMETER_INTEGER;
  white_balance_descriptor.description = "White balance in K.";
  white_balance_descriptor.read_only = false;
  white_balance_descriptor.integer_range.push_back(white_balance_range);
  declare_parameter("white_balance", 4000, white_balance_descriptor);

  rcl_interfaces::msg::IntegerRange gain_range;
  gain_range.from_value = 0;
  gain_range.to_value = 128;
  gain_range.step = 1;
  rcl_interfaces::msg::ParameterDescriptor gain_descriptor;
  gain_descriptor.name = "gain";
  gain_descriptor.type = rclcpp::ParameterType::PARAMETER_INTEGER;
  gain_descriptor.description = "Sensor gain";
  gain_descriptor.read_only = false;
  gain_descriptor.integer_range.push_back(gain_range);
  declare_parameter("gain", 16, gain_descriptor);

  rcl_interfaces::msg::ParameterDescriptor streaming_descriptor;
  streaming_descriptor.name = "streaming";
  streaming_descriptor.type = rclcpp::ParameterType::PARAMETER_BOOL;
  streaming_descriptor.description =
      "Toggle continuous streaming (true) vs snapshot on-demand (false) mode.";
  streaming_descriptor.read_only = false;
  declare_parameter("streaming", false, streaming_descriptor);
  streaming_ = get_parameter("streaming").as_bool();
}

// PreSetParametersCallback is used to add or adjust the parameter vector
void AdapterNode::PreSetParametersCallback(
    std::vector<rclcpp::Parameter>& parameters) {
  const bool sets_exposure =
      std::find_if(parameters.begin(), parameters.end(),
                   [](const rclcpp::Parameter& param) {
                     return param.get_name() == "exposure";
                   }) != parameters.end();
  const bool sets_gain = std::find_if(parameters.begin(), parameters.end(),
                                      [](const rclcpp::Parameter& param) {
                                        return param.get_name() == "gain";
                                      }) != parameters.end();
  const bool sets_auto_exposure =
      std::find_if(parameters.begin(), parameters.end(),
                   [](const rclcpp::Parameter& param) {
                     return param.get_name() == "auto_exposure";
                   }) != parameters.end();
  if ((sets_exposure || sets_gain) && !sets_auto_exposure) {
    parameters.insert(parameters.begin(),
                      rclcpp::Parameter("auto_exposure", false));
  }

  // it seems white balance can't be handled this way; it always
  // resets white balance to a known value whenever it is disabled.
  // This probably needs to be handled by querying if auto_white_balance
  // is set to true, and if it is, set it to false, and start a one-shot
  // timer that will set the target white balance value after 100ms or so.
  const bool sets_white_balance =
      std::find_if(parameters.begin(), parameters.end(),
                   [](const rclcpp::Parameter& param) {
                     return param.get_name() == "white_balance";
                   }) != parameters.end();
  const bool sets_auto_white_balance =
      std::find_if(parameters.begin(), parameters.end(),
                   [](const rclcpp::Parameter& param) {
                     return param.get_name() == "auto_white_balance";
                   }) != parameters.end();
  if (sets_white_balance && !sets_auto_white_balance) {
    parameters.insert(parameters.begin(),
                      rclcpp::Parameter("auto_white_balance", false));
  }
}

rcl_interfaces::msg::SetParametersResult AdapterNode::SetParametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  fps_reset_in_current_set_ = false;
  rcl_interfaces::msg::SetParametersResult result;
  if (IsMainStopRequested()) {
    result.successful = false;
    result.reason = "Adapter node is shutting down";
    return result;
  }
  result.successful = true;
  std::optional<double> requested_fps;
  for (const rclcpp::Parameter& parameter : parameters) {
    if (parameter.get_name() == "exposure") {
      if (parameter.as_double() < 0.0001 || parameter.as_double() > 0.1) {
        result.successful = false;
        result.reason = "Exposure must be between 0.0001 and 0.1";
        break;
      }
    } else if (parameter.get_name() == "white_balance") {
      if (parameter.as_int() < 2800 || parameter.as_int() > 6500) {
        result.successful = false;
        result.reason = "White balance must be between 2800 and 6500";
        break;
      }
    } else if (parameter.get_name() == "gain") {
      if (parameter.as_int() < 0 || parameter.as_int() > 128) {
        result.successful = false;
        result.reason = "Gain must be between 0 and 128";
        break;
      }
    } else if (parameter.get_name() == "fps") {
      if (parameter.as_double() != 5.0 && parameter.as_double() != 10.0 &&
          parameter.as_double() != 15.0 && parameter.as_double() != 30.0) {
        result.successful = false;
        result.reason =
            "fps must be either 5, 10, 15, or 30, and fit in 1 gigabit/sec.";
        break;
      }
      requested_fps = parameter.as_double();
    }
  }

  if (result.successful && requested_fps.has_value()) {
    if (fps_ == *requested_fps) {
      RCLCPP_INFO(get_logger(), "Ignoring identical FPS request: %.1f", fps_);
    } else {
      const double previous_fps = fps_;
      RCLCPP_INFO(get_logger(),
                  "Resetting camera to change fps from %.1f to %.1f", fps_,
                  *requested_fps);
      fps_ = *requested_fps;
      {
        absl::MutexLock timeout_lock(&timeout_mutex_);
        t_last_color_image_ = get_clock()->now();
        t_last_left_ir_image_ = get_clock()->now();
        t_last_right_ir_image_ = get_clock()->now();
        t_last_depth_image_ = get_clock()->now();
      }

      const absl::Status status = CreateOrbbecNode(parameters);
      if (!status.ok()) {
        fps_ = previous_fps;
        result.successful = false;
        result.reason = std::string(status.message());
        // The previous driver was torn down and recreation failed; exit Main()
        // so the spawner cleans up and respawns a fresh adapter.
        CancelMainExecutor();
      } else {
        fps_reset_in_current_set_ = true;
      }
    }
  }
  return result;
}

// PostSetParametersCallback() is where we use the validated parameters
// in this case by forwarding them to the Orbbec Driver node.
void AdapterNode::PostSetParametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  // If SetParametersCallback just reset the camera for an FPS change, stream
  // enable flags were already applied in CreateOrbbecNodeOptions().
  const bool reset_complete = fps_reset_in_current_set_;
  fps_reset_in_current_set_ = false;

  // Now, handle everything _other_ than fps
  for (const rclcpp::Parameter& parameter : parameters) {
    std::string value_str = "(type not converted to string)";
    if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      value_str = parameter.as_bool() ? "true" : "false";
    } else if (parameter.get_type() ==
               rclcpp::ParameterType::PARAMETER_DOUBLE) {
      value_str = absl::StrFormat("%.6f", parameter.as_double());
    } else if (parameter.get_type() ==
               rclcpp::ParameterType::PARAMETER_INTEGER) {
      value_str = absl::StrFormat("%d", parameter.as_int());
    } else if (parameter.get_type() ==
               rclcpp::ParameterType::PARAMETER_STRING) {
      value_str = parameter.as_string();
    }
    RCLCPP_INFO(get_logger(), "PostSetParametersCallback: %s %s",
                parameter.get_name().c_str(), value_str.c_str());

    // Set the parameter by using the relevant service client to
    // send an async request.
    if (parameter.get_name() == "exposure") {
      CallAsyncSet(set_exposure_client_,
                   static_cast<int>(10000.0 * parameter.as_double()));
    } else if (parameter.get_name() == "auto_exposure") {
      CallAsyncSet(set_auto_exposure_client_, parameter.as_bool());
    } else if (parameter.get_name() == "auto_white_balance") {
      // This one is tricky. Only disable it if it's requested to be disabled
      // and it is currently enabled. If it is "re-disabled" while already
      // set to disabled, then it resets the target white balance.
      // But we don't want it to "get stuck", if the driver reboots, so always
      // send requests to enable it.
      if ((parameter.as_bool() != auto_white_balance_) || parameter.as_bool()) {
        CallAsyncSet(set_auto_white_balance_client_, parameter.as_bool(),
                     &auto_white_balance_);
      }
    } else if (parameter.get_name() == "white_balance") {
      CallAsyncSet(set_white_balance_client_, parameter.as_int());
    } else if (parameter.get_name() == "gain") {
      CallAsyncSet(set_gain_client_, parameter.as_int());
    } else if (parameter.get_name() == "enable_rgb" && !reset_complete) {
      absl::MutexLock timeout_lock(&timeout_mutex_);
      t_last_color_image_ = get_clock()->now();
      CallAsyncSet(toggle_color_client_, parameter.as_bool());
    } else if (parameter.get_name() == "enable_left_ir" && !reset_complete) {
      absl::MutexLock timeout_lock(&timeout_mutex_);
      t_last_left_ir_image_ = get_clock()->now();
      CallAsyncSet(toggle_left_ir_client_, parameter.as_bool());
    } else if (parameter.get_name() == "enable_right_ir" && !reset_complete) {
      absl::MutexLock timeout_lock(&timeout_mutex_);
      t_last_right_ir_image_ = get_clock()->now();
      CallAsyncSet(toggle_right_ir_client_, parameter.as_bool());
    } else if (parameter.get_name() == "enable_depth" && !reset_complete) {
      absl::MutexLock timeout_lock(&timeout_mutex_);
      t_last_depth_image_ = get_clock()->now();
      CallAsyncSet(toggle_depth_client_, parameter.as_bool());
    } else if (parameter.get_name() == "enable_laser") {
      CallAsyncSet(set_laser_enable_client_, parameter.as_bool());
    } else if (parameter.get_name() == "streaming") {
      streaming_ = parameter.as_bool();
      RCLCPP_INFO(get_logger(), "Streaming parameter set to: %s",
                  streaming_ ? "true (pipelined triggering)" : "false (snapshot on-demand)");
      if (streaming_) {
        absl::MutexLock lock(&mutex_);
        if (software_trigger_client_) {
          auto trigger_req = std::make_shared<std_srvs::srv::SetBool::Request>();
          trigger_req->data = true;
          software_trigger_client_->async_send_request(trigger_req);
        }
      }
    }
  }
}

bool AdapterNode::IsMainStopRequested() const {
  absl::MutexLock lock(&main_executor_mutex_);
  return main_stop_requested_;
}

void AdapterNode::CancelMainExecutor() {
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  {
    absl::MutexLock lock(&main_executor_mutex_);
    main_stop_requested_ = true;
    executor = main_executor_;
  }
  if (executor && rclcpp::ok()) {
    try {
      executor->cancel();
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Exception cancelling main executor: %s",
                  e.what());
    }
  }
}

void AdapterNode::StopMainExecutor() {
  CancelMainExecutor();
  if (!thread_.joinable() ||
      thread_.get_id() == std::this_thread::get_id()) {
    return;
  }
  // Retry cancel() until Main() exits, closing the window where cancel() ran
  // just before executor->spin() set its internal spinning flag.
  while (!HasExitedThread()) {
    CancelMainExecutor();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  thread_.join();
}

absl::Status AdapterNode::Main() {
  RCLCPP_INFO(get_logger(), "AdapterNode::Main()");
  {
    absl::MutexLock timeout_lock(&timeout_mutex_);
    t_last_color_image_ = get_clock()->now();
    t_last_left_ir_image_ = get_clock()->now();
    t_last_right_ir_image_ = get_clock()->now();
    t_last_depth_image_ = get_clock()->now();
  }
  // use 4 threads just to ensure we keep some free
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 4);
  liveness_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
    bool should_reboot = false;
    {
      absl::MutexLock timeout_lock(&timeout_mutex_);
      const rclcpp::Time t = get_clock()->now();

      if (streaming_) {
        if (IsRgbEnabled() && (t - t_last_color_image_).seconds() > 30.0) {
          RCLCPP_ERROR(get_logger(),
                       "No new color image arrived for 30 seconds");
          should_reboot = true;
        }
        if (IsLeftIrEnabled() &&
            (t - t_last_left_ir_image_).seconds() > 30.0) {
          RCLCPP_ERROR(get_logger(),
                       "No new left IR image arrived for 30 seconds");
          should_reboot = true;
        }
        if (IsRightIrEnabled() &&
            (t - t_last_right_ir_image_).seconds() > 30.0) {
          RCLCPP_ERROR(get_logger(),
                       "No new right IR image arrived for 30 seconds");
          should_reboot = true;
        }
        if (IsDepthEnabled() && (t - t_last_depth_image_).seconds() > 30.0) {
          RCLCPP_ERROR(get_logger(),
                       "No new depth image arrived for 30 seconds");
          should_reboot = true;
        }
      }
    }

    if (should_reboot) {
      {
        absl::MutexLock timeout_lock(&timeout_mutex_);
        t_last_color_image_ = get_clock()->now();
        t_last_left_ir_image_ = get_clock()->now();
        t_last_right_ir_image_ = get_clock()->now();
        t_last_depth_image_ = get_clock()->now();
      }
      if (reboot_count_++ < 1) {
        // Try to reboot the device
        absl::MutexLock lock(&SpawnerNode::s_discovery_mutex);
        rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reboot_client =
            create_client<std_srvs::srv::Empty>(absl::StrFormat(
                "/orbbec/camera_%s/reboot_device", serial_));
        reboot_client->async_send_request(
            std::make_shared<std_srvs::srv::Empty::Request>(),
            [this](
                rclcpp::Client<std_srvs::srv::Empty>::SharedFuture future) {
              if (future.valid()) {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(),
                            "Received valid future from reboot client");
              } else {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Did not receive a valid future from reboot client");
              }
            });
      } else {
        // Tear down this node. The spawner will re-spawn it soon.
        this->CancelMainExecutor();
      }
    }
  });

  executor->add_node(this->get_node_base_interface());
  {
    absl::MutexLock lock(&main_executor_mutex_);
    if (main_stop_requested_) {
      RCLCPP_INFO(get_logger(),
                  "Stop requested before spin; exiting AdapterNode::Main()");
      return absl::OkStatus();
    }
    main_executor_ = executor;
  }
  executor->spin();
  {
    absl::MutexLock lock(&main_executor_mutex_);
    main_executor_.reset();
  }
  if (liveness_timer_) {
    liveness_timer_->cancel();
  }
  RCLCPP_INFO(get_logger(), "Exiting AdapterNode::Main()");
  return absl::OkStatus();
}

absl::StatusOr<snapshot_interfaces::srv::Describe::Response>
AdapterNode::BuildDescribeResponse() {
  snapshot_interfaces::srv::Describe::Response response;
  absl::MutexLock lock(&mutex_);
  absl::Status populate_status = PopulateExtrinsicsIfNeeded();
  if (!populate_status.ok()) {
    return populate_status;
  }

  if (IsRgbEnabled()) {
    if (!color_camera_info_) {
      return absl::UnavailableError(
          "CameraInfo not yet received (waiting for RGB)");
    }
    response.sensors.push_back(BuildSensorInformation(
        *color_camera_info_, "rgb", ColorImageTopic(), *color_transform_));
  }

  if (IsLeftIrEnabled()) {
    if (!left_ir_camera_info_) {
      return absl::UnavailableError(
          "CameraInfo not yet received (waiting for left IR)");
    }
    response.sensors.push_back(
        BuildSensorInformation(*left_ir_camera_info_, "ir_left",
                               LeftIrImageTopic(), *left_ir_transform_));
  }

  if (IsRightIrEnabled()) {
    if (!right_ir_camera_info_) {
      return absl::UnavailableError(
          "CameraInfo not yet received (waiting for right IR)");
    }
    response.sensors.push_back(
        BuildSensorInformation(*right_ir_camera_info_, "ir_right",
                               RightIrImageTopic(), *right_ir_transform_));
  }

  if (IsDepthEnabled()) {
    if (!color_camera_info_) {
      return absl::UnavailableError(
          "CameraInfo not yet received (waiting for color for depth)");
    }
    response.sensors.push_back(BuildSensorInformation(
        *color_camera_info_, "depth", DepthImageTopic(), *color_transform_));
  }

  return response;
}

absl::StatusOr<snapshot_interfaces::srv::Snapshot::Response>
AdapterNode::BuildSnapshotResponse() {
  snapshot_interfaces::srv::Snapshot::Response response;

  if (!streaming_) {
    uint64_t target_color_count = 0;
    uint64_t target_left_ir_count = 0;
    uint64_t target_right_ir_count = 0;
    uint64_t target_depth_count = 0;
    {
      absl::MutexLock lock(&mutex_);
      target_color_count = color_frame_count_;
      target_left_ir_count = left_ir_frame_count_;
      target_right_ir_count = right_ir_frame_count_;
      target_depth_count = depth_frame_count_;
    }

    if (software_trigger_client_) {
      auto trigger_req = std::make_shared<std_srvs::srv::SetBool::Request>();
      trigger_req->data = true;
      software_trigger_client_->async_send_request(trigger_req);
    }

    {
      absl::MutexLock lock(&mutex_);
      auto all_new_frames_arrived = [this, target_color_count,
                                     target_left_ir_count,
                                     target_right_ir_count,
                                     target_depth_count]() {
        if (this->IsRgbEnabled() &&
            (!this->color_camera_info_ ||
             this->color_frame_count_ == target_color_count)) {
          // RCLCPP_INFO(get_logger(), "no rgb image yet");
          return false;
        }
        if (this->IsLeftIrEnabled() &&
            (!this->left_ir_camera_info_ ||
             this->left_ir_frame_count_ == target_left_ir_count)) {
          // RCLCPP_INFO(get_logger(), "no left IR image yet");
          return false;
        }
        if (this->IsRightIrEnabled() &&
            (!this->right_ir_camera_info_ ||
             this->right_ir_frame_count_ == target_right_ir_count)) {
          // RCLCPP_INFO(get_logger(), "no right IR image yet");
          return false;
        }

        // The depth image is registered to the color image, so it needs the
        // color_camera_info here.
        if (this->IsDepthEnabled() &&
            (!this->color_camera_info_ ||
             this->depth_frame_count_ == target_depth_count)) {
          // RCLCPP_INFO(get_logger(), "no depth image yet");
          return false;
        }
        return true;
      };
      if (!mutex_.AwaitWithTimeout(
              absl::Condition(&all_new_frames_arrived), kImageDeadline)) {
        return absl::DeadlineExceededError(
            absl::StrFormat("Image(s) did not arrive within %s",
                            absl::FormatDuration(kImageDeadline)));
      }
    }
  }

  // In streaming mode, proactively trigger the NEXT frame right after
  // AwaitWithTimeout() unblocks so the camera exposes the next frame in the background.
  if (streaming_ && software_trigger_client_) {
    auto next_trigger_req = std::make_shared<std_srvs::srv::SetBool::Request>();
    next_trigger_req->data = true;
    software_trigger_client_->async_send_request(next_trigger_req);
  }

  std::optional<double> ir_color_dt;
  // Lock and copy the most recent CameraInfo and Image messages
  {
    absl::MutexLock lock(&mutex_);

    if (IsRgbEnabled()) {
      if (!color_camera_info_) {
        return absl::UnavailableError("Color CameraInfo not yet received");
      }
      if (!color_image_) {
        return absl::UnavailableError("Color image not yet received");
      }
      snapshot_interfaces::msg::ImageSnapshot color_snapshot;
      color_snapshot.topic_name = ColorImageTopic();
      color_snapshot.camera_info = *color_camera_info_;
      color_snapshot.image = *color_image_;
      response.images.push_back(std::move(color_snapshot));
    }

    if (IsLeftIrEnabled()) {
      if (!left_ir_camera_info_) {
        return absl::UnavailableError("Left IR CameraInfo not yet received");
      }
      if (!left_ir_image_) {
        return absl::UnavailableError("Left IR Image not yet received");
      }
      snapshot_interfaces::msg::ImageSnapshot left_ir_snapshot;
      left_ir_snapshot.topic_name = LeftIrImageTopic();
      left_ir_snapshot.camera_info = *left_ir_camera_info_;
      left_ir_snapshot.image = *left_ir_image_;
      response.images.push_back(std::move(left_ir_snapshot));
    }

    if (IsRightIrEnabled()) {
      if (!right_ir_camera_info_) {
        return absl::UnavailableError("Right IR CameraInfo not yet received");
      }
      if (!right_ir_image_) {
        return absl::UnavailableError("Right IR Image not yet received");
      }
      snapshot_interfaces::msg::ImageSnapshot right_ir_snapshot;
      right_ir_snapshot.topic_name = RightIrImageTopic();
      right_ir_snapshot.camera_info = *right_ir_camera_info_;
      right_ir_snapshot.image = *right_ir_image_;
      response.images.push_back(std::move(right_ir_snapshot));
    }

    if (IsDepthEnabled()) {
      if (!color_camera_info_) {
        return absl::UnavailableError("Color CameraInfo not yet received.");
      }
      if (!depth_image_) {
        return absl::UnavailableError("Depth image not yet received");
      }
      snapshot_interfaces::msg::ImageSnapshot depth_snapshot;
      depth_snapshot.topic_name = DepthImageTopic();
      // The depth image is registered to the color image, so we copy it here.
      depth_snapshot.camera_info = *color_camera_info_;
      sensor_msgs::msg::Image depth_copy = *depth_image_;

      // The Orbbec camera returns the depth image as 16-bit images in
      // millimeters. We want to convert that to 32-bit float (meters) for
      // Flowstate.
      depth_snapshot.image.header = depth_copy.header;
      depth_snapshot.image.height = depth_copy.height;
      depth_snapshot.image.width = depth_copy.width;
      depth_snapshot.image.encoding = sensor_msgs::image_encodings::TYPE_32FC1;
      depth_snapshot.image.is_bigendian = false;
      depth_snapshot.image.step = 4 * depth_snapshot.image.width;
      depth_snapshot.image.data.resize(depth_snapshot.image.step *
                                       depth_snapshot.image.height);
      // Use OpenCV's amazingly optimized implementation to do the conversion
      const cv::Mat depth_unsigned(depth_copy.height, depth_copy.width, CV_16U,
                                   depth_copy.data.data());
      cv::Mat depth_float(depth_snapshot.image.height,
                          depth_snapshot.image.width, CV_32F,
                          depth_snapshot.image.data.data());
      depth_unsigned.convertTo(depth_float, CV_32F, 0.001);

      response.images.push_back(std::move(depth_snapshot));
    }

    if (color_image_ && left_ir_image_) {
      ir_color_dt = rclcpp::Time(color_image_->header.stamp).seconds() -
                    rclcpp::Time(left_ir_image_->header.stamp).seconds();
    }
  }
  if (ir_color_dt.has_value()) {
    RCLCPP_INFO(get_logger(), "snapshot IR-color dt = %.6f", *ir_color_dt);
  }
  return response;
}

// If the extrinsics transforms have not yet been populated, use TF
// to query them. They should be published shortly after the Orbbec
// node starts running.
absl::Status AdapterNode::PopulateExtrinsicsIfNeeded() {
  if (color_transform_ && right_ir_transform_ && left_ir_transform_) {
    return absl::OkStatus();
  }

  if (!tf_buffer_) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  if (software_trigger_client_) {
    auto trigger_req = std::make_shared<std_srvs::srv::SetBool::Request>();
    trigger_req->data = true;
    software_trigger_client_->async_send_request(trigger_req);
  }

  const std::string color_frame =
      absl::StrFormat("orbbec_%s_color_optical_frame", serial_);
  const std::string right_ir_frame =
      absl::StrFormat("orbbec_%s_right_ir_optical_frame", serial_);
  const std::string left_ir_frame =
      absl::StrFormat("orbbec_%s_left_ir_optical_frame", serial_);

  try {
    color_transform_ = std::make_unique<geometry_msgs::msg::TransformStamped>(
        tf_buffer_->lookupTransform(color_frame, color_frame,
                                    tf2::TimePointZero,
                                    tf2::durationFromSec(0.5)));
    right_ir_transform_ =
        std::make_unique<geometry_msgs::msg::TransformStamped>(
            tf_buffer_->lookupTransform(color_frame, right_ir_frame,
                                        tf2::TimePointZero,
                                        tf2::durationFromSec(0.5)));
    left_ir_transform_ = std::make_unique<geometry_msgs::msg::TransformStamped>(
        tf_buffer_->lookupTransform(color_frame, left_ir_frame,
                                    tf2::TimePointZero,
                                    tf2::durationFromSec(0.5)));
  } catch (const tf2::TransformException& ex) {
    return absl::UnavailableError(
        absl::StrFormat("TF exception: %s", ex.what()));
  }

  RCLCPP_INFO(get_logger(),
              "color extrinsics: [%.4f, %.4f, %.4f], [%.4f, %.4f, %.4f, %.4f]",
              color_transform_->transform.translation.x,
              color_transform_->transform.translation.y,
              color_transform_->transform.translation.z,
              color_transform_->transform.rotation.x,
              color_transform_->transform.rotation.y,
              color_transform_->transform.rotation.z,
              color_transform_->transform.rotation.w);

  RCLCPP_INFO(
      get_logger(),
      "right_ir extrinsics: [%.4f, %.4f, %.4f], [%.4f, %.4f, %.4f, %.4f]",
      right_ir_transform_->transform.translation.x,
      right_ir_transform_->transform.translation.y,
      right_ir_transform_->transform.translation.z,
      right_ir_transform_->transform.rotation.x,
      right_ir_transform_->transform.rotation.y,
      right_ir_transform_->transform.rotation.z,
      right_ir_transform_->transform.rotation.w);

  RCLCPP_INFO(
      get_logger(),
      "left_ir extrinsics: [%.4f, %.4f, %.4f], [%.4f, %.4f, %.4f, %.4f]",
      left_ir_transform_->transform.translation.x,
      left_ir_transform_->transform.translation.y,
      left_ir_transform_->transform.translation.z,
      left_ir_transform_->transform.rotation.x,
      left_ir_transform_->transform.rotation.y,
      left_ir_transform_->transform.rotation.z,
      left_ir_transform_->transform.rotation.w);

  tf_listener_.reset();
  tf_buffer_.reset();

  return absl::OkStatus();
}

std::string AdapterNode::OrbbecNodeNamespace() {
  return std::string(kOrbbecNodeNamespacePrefix) + serial_;
}

rclcpp::NodeOptions AdapterNode::CreateOrbbecNodeOptions(
    const std::string& serial,
    const std::vector<rclcpp::Parameter>& pending_parameters) {
  const std::string camera_name = std::string("orbbec_") + serial;

  auto get_bool_param = [this, &pending_parameters](const std::string& name,
                                                    bool default_value) {
    bool value = default_value;
    get_parameter<bool>(name, value);
    for (const rclcpp::Parameter& param : pending_parameters) {
      if (param.get_name() == name &&
          param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        value = param.as_bool();
      }
    }
    return value;
  };

  const bool rgb_enabled = get_bool_param("enable_rgb", true);
  const bool depth_enabled = get_bool_param("enable_depth", true);
  const bool left_ir_enabled = get_bool_param("enable_left_ir", true);
  const bool right_ir_enabled = get_bool_param("enable_right_ir", true);
  const bool enable_laser = get_bool_param("enable_laser", true);

  rclcpp::NodeOptions options =
      rclcpp::NodeOptions()
          .use_intra_process_comms(true)
          .append_parameter_override(
              rclcpp::Parameter("camera_name", camera_name))
          .append_parameter_override(rclcpp::Parameter("serial_number", serial))
          .append_parameter_override(
              rclcpp::Parameter("sync_mode", "SOFTWARE_TRIGGERING"))
          .append_parameter_override(
              rclcpp::Parameter("software_trigger_enabled", false))
          .append_parameter_override(
              rclcpp::Parameter("software_trigger_period", 200))
          .append_parameter_override(
              rclcpp::Parameter("enable_frame_sync", true))
          .append_parameter_override(
              rclcpp::Parameter("frame_aggregate_mode", "full_frame"))
          .append_parameter_override(
              rclcpp::Parameter("diagnostic_period", -1.0))
          .append_parameter_override(
              rclcpp::Parameter("enumerate_net_device", true));

  if (rgb_enabled) {
    options =
        options
            .append_parameter_override(
                rclcpp::Parameter("color_fps", static_cast<int>(fps_)))
            .append_parameter_override(rclcpp::Parameter("color_format", "RGB"))
            .append_parameter_override(rclcpp::Parameter("color_width", 1280))
            .append_parameter_override(rclcpp::Parameter("color_height", 800))
            .append_parameter_override(rclcpp::Parameter("color_sharpness", 50))
            .append_parameter_override(rclcpp::Parameter("enable_color", true));
  } else {
    options = options.append_parameter_override(
        rclcpp::Parameter("enable_color", false));
  }

  if (depth_enabled) {
    options =
        options
            .append_parameter_override(
                rclcpp::Parameter("depth_fps", static_cast<int>(fps_)))
            .append_parameter_override(rclcpp::Parameter("enable_depth", true));
  } else {
    options = options.append_parameter_override(
        rclcpp::Parameter("enable_depth", false));
  }

  if (left_ir_enabled) {
    options =
        options
            .append_parameter_override(
                rclcpp::Parameter("left_ir_fps", static_cast<int>(fps_)))
            .append_parameter_override(
                rclcpp::Parameter("left_ir_format", "Y8"))
            .append_parameter_override(rclcpp::Parameter("left_ir_width", 1280))
            .append_parameter_override(rclcpp::Parameter("left_ir_height", 800))
            .append_parameter_override(
                rclcpp::Parameter("enable_left_ir", true));
  } else {
    options = options.append_parameter_override(
        rclcpp::Parameter("enable_left_ir", false));
  }

  if (right_ir_enabled) {
    options = options
                  .append_parameter_override(
                      rclcpp::Parameter("right_ir_fps", static_cast<int>(fps_)))
                  .append_parameter_override(
                      rclcpp::Parameter("right_ir_format", "Y8"))
                  .append_parameter_override(
                      rclcpp::Parameter("right_ir_width", 1280))
                  .append_parameter_override(
                      rclcpp::Parameter("right_ir_height", 800))
                  .append_parameter_override(
                      rclcpp::Parameter("enable_right_ir", true));
  } else {
    options = options.append_parameter_override(
        rclcpp::Parameter("enable_right_ir", false));
  }

  options = options.append_parameter_override(
      rclcpp::Parameter("enable_laser", enable_laser));

  if (depth_enabled && rgb_enabled) {
    RCLCPP_INFO(get_logger(), "Enabling depth registration");
    // The Gemini 335 hardware cannot handle 1280x800 registration in hardware
    // so we need to explicitly ask it to do software depth registration.
    options =
        options
            .append_parameter_override(
                rclcpp::Parameter("depth_registration", true))
            .append_parameter_override(rclcpp::Parameter("align_mode", "SW"));
  } else {
    RCLCPP_INFO(
        get_logger(),
        "Depth registration not enabled: requires depth and color at startup");
  }
  return options;
}

bool AdapterNode::IsRgbEnabled() const {
  bool enable_rgb = true;
  get_parameter<bool>("enable_rgb", enable_rgb);
  return enable_rgb;
}

bool AdapterNode::IsDepthEnabled() const {
  bool enable_depth = true;
  get_parameter<bool>("enable_depth", enable_depth);
  return enable_depth;
}

bool AdapterNode::IsLeftIrEnabled() const {
  bool enable_left_ir = true;
  get_parameter<bool>("enable_left_ir", enable_left_ir);
  return enable_left_ir;
}

bool AdapterNode::IsRightIrEnabled() const {
  bool enable_right_ir = true;
  get_parameter<bool>("enable_right_ir", enable_right_ir);
  return enable_right_ir;
}

absl::Status AdapterNode::CreateOrbbecNode(
    const std::vector<rclcpp::Parameter>& pending_parameters) {
  SpawnerNode::ScopedResetGuard reset_guard;
  absl::MutexLock lock(&orbbec_mutex_);
  RCLCPP_INFO(get_logger(), "Creating OBCameraNodeDriver for %s",
              serial_.c_str());
  const bool was_reset =
      (orbbec_node_ != nullptr) || (orbbec_thread_ != nullptr) ||
      (orbbec_executor_ != nullptr);
  if (was_reset) {
    RCLCPP_INFO(get_logger(), "Orbbec node already existed. Destroying it");
    DestroyOrbbecNode();
    // Brief cooldown for the Ethernet camera session to settle before
    // recreating OBCameraNodeDriver, while staying within RosImageSource's
    // 10s Zenoh set_parameters timeout.
    RCLCPP_INFO(get_logger(), "Waiting 2s before recreating orbbec_node");
    if (!rclcpp::sleep_for(std::chrono::seconds(2))) {
      return absl::CancelledError("ROS shutdown during Orbbec reset cooldown");
    }
  }

  if (IsMainStopRequested()) {
    return absl::CancelledError("Adapter node is shutting down");
  }

  const rclcpp::NodeOptions options =
      CreateOrbbecNodeOptions(serial_, pending_parameters);
  try {
    absl::MutexLock discovery_lock(&SpawnerNode::s_discovery_mutex);
    const absl::Cleanup restore_signals = [] {
      RestoreDefaultSignalHandlers();
    };
    orbbec_node_ = std::make_unique<orbbec_camera::OBCameraNodeDriver>(
        std::string(kOrbbecNodeName), OrbbecNodeNamespace(), options);
  } catch (const std::exception& e) {
    const std::string msg =
        absl::StrFormat("Failed to create OBCameraNodeDriver: %s", e.what());
    RCLCPP_FATAL(get_logger(), "%s", msg.c_str());
    return absl::InternalError(msg);
  }

  try {
    StartOrbbecExecutorThread();

    // Keep parameter-triggered reset sleep short enough that the synchronous
    // set_parameters callback completes within the 10s Zenoh service timeout.
    const auto startup_wait =
        was_reset ? std::chrono::seconds(2) : std::chrono::seconds(5);
    RCLCPP_INFO(get_logger(), "Sleeping %llds to allow Orbbec thread to start",
                static_cast<long long>(startup_wait.count()));
    if (!rclcpp::sleep_for(startup_wait)) {
      DestroyOrbbecNode();
      return absl::CancelledError("ROS shutdown during Orbbec startup");
    }

    if (IsMainStopRequested()) {
      DestroyOrbbecNode();
      return absl::CancelledError("Adapter node is shutting down");
    }

    StartWarmupSnapshotTimer();
  } catch (const std::exception& e) {
    DestroyOrbbecNode();
    const std::string msg = absl::StrFormat(
        "Failed to start Orbbec executor or warmup timer: %s", e.what());
    RCLCPP_ERROR(get_logger(), "%s", msg.c_str());
    return absl::InternalError(msg);
  } catch (...) {
    DestroyOrbbecNode();
    throw;
  }

  return absl::OkStatus();
}

void AdapterNode::StartOrbbecExecutorThread() {
  orbbec_executor_ =
      std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  orbbec_executor_->add_node(orbbec_node_->get_node_base_interface());
  orbbec_stop_requested_.store(false);
  rclcpp::executors::SingleThreadedExecutor* executor = orbbec_executor_.get();
  orbbec_thread_ = std::make_unique<std::thread>([this, executor]() {
    while (rclcpp::ok() && !this->orbbec_stop_requested_.load()) {
      executor->spin_once(std::chrono::milliseconds(100));
    }
  });
}

void AdapterNode::StartWarmupSnapshotTimer() {
  warmup_snapshot_count_ = 0;
  initial_snapshot_timer_ =
      create_wall_timer(std::chrono::milliseconds(500), [this]() {
        absl::StatusOr<snapshot_interfaces::srv::Snapshot::Response> response =
            this->BuildSnapshotResponse();
        if (!response.ok()) {
          RCLCPP_ERROR(get_logger(), "Initial snapshot %d error: %s",
                       this->warmup_snapshot_count_,
                       std::string(response.status().message()).c_str());
        } else {
          RCLCPP_INFO(get_logger(), "Initial snapshot %d OK",
                      this->warmup_snapshot_count_);
        }
        this->warmup_snapshot_count_++;
        if (this->warmup_snapshot_count_ > 20 &&
            this->initial_snapshot_timer_) {
          this->initial_snapshot_timer_->cancel();
        }
      });
}

void AdapterNode::DestroyOrbbecNode() {
  if (initial_snapshot_timer_) {
    initial_snapshot_timer_->cancel();
    initial_snapshot_timer_.reset();
  }
  orbbec_stop_requested_.store(true);
  if (orbbec_executor_ && rclcpp::ok()) {
    try {
      orbbec_executor_->cancel();
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Exception cancelling orbbec_executor: %s",
                  e.what());
    }
  }
  if (orbbec_thread_) {
    if (orbbec_thread_->joinable()) {
      RCLCPP_INFO(get_logger(), "Joining orbbec_thread");
      orbbec_thread_->join();
      RCLCPP_INFO(get_logger(), "Done joining orbbec_thread");
    }
    orbbec_thread_.reset();
  }
  if (orbbec_executor_) {
    orbbec_executor_.reset();
  }
  if (orbbec_node_) {
    RCLCPP_INFO(get_logger(), "Destroying orbbec_node");
    absl::MutexLock discovery_lock(&SpawnerNode::s_discovery_mutex);
    orbbec_node_.reset();
  }
}

}  // namespace flowstate_orbbec
