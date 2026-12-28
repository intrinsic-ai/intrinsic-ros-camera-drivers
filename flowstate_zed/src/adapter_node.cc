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

#include "flowstate_zed/adapter_node.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "absl/base/thread_annotations.h"
#include "absl/cleanup/cleanup.h"
#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/str_cat.h"
#include "absl/synchronization/mutex.h"
#include "absl/synchronization/notification.h"
#include "absl/time/time.h"
#include "absl/types/span.h"
#include "flowstate_zed/camera_discovery.h"
#include "flowstate_zed/image_conversion.h"
#include "flowstate_zed/stereo_extrinsics.h"
#include "flowstate_zed/zed_parameters.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sl/Camera.hpp"
#include "snapshot_interfaces/msg/image_snapshot.hpp"
#include "std_msgs/msg/header.hpp"
#include "zed_components/zed_camera_component.hpp"
#include "zed_components/zed_camera_one_component.hpp"

namespace flowstate_zed {

using ::sensor_msgs::msg::CameraInfo;
using ::sensor_msgs::msg::Image;
using ::snapshot_interfaces::msg::ImageSnapshot;

namespace {

constexpr absl::Duration kImageDeadline = absl::Seconds(5);
constexpr absl::Duration kStartupDeadline = absl::Seconds(8);
// A streaming camera silent for this long ends the adapter; the spawner
// recreates it. Startup uses a longer budget because Argus serializes GMSL
// opens across cameras on multi-camera boxes.
constexpr std::chrono::seconds kLivenessTimeout(15);
constexpr std::chrono::seconds kStartupLivenessTimeout(60);
constexpr std::chrono::seconds kLivenessPollPeriod(1);
constexpr std::chrono::milliseconds kSubExecutorSpinSlice(100);
constexpr std::chrono::milliseconds kWrapperStartupSpinSlice(20);
constexpr std::chrono::milliseconds kWrapperSteadySpinSlice(100);
constexpr size_t kServiceExecutorThreads = 3;
constexpr size_t kSubscriptionQueueDepth = 5;
// Longest wait for the subscription thread to work through its queues.
constexpr absl::Duration kDrainTimeout = absl::Seconds(1);
// Longest wait for a wrapper that ROS shutdown is still closing.
constexpr absl::Duration kWrapperCloseTimeout = absl::Seconds(10);

void CancelQuietly(rclcpp::Executor& executor) {
  try {
    executor.cancel();
  } catch (const std::exception&) {
    // Already cancelled or rclcpp is shutting down.
  }
}

// Opens the stereo camera through the ZED SDK, reads the factory unrectified
// stereo transform in IMAGE/METER coordinates, converts it into Flowstate's
// camera_t_sensor (left_t_right) convention, and closes the camera. The camera
// must not be open elsewhere.
absl::StatusOr<geometry_msgs::msg::Transform> ReadRightSensorPose(
    uint32_t serial_number) {
  sl::InitParameters init;
  init.input.setFromSerialNumber(serial_number);
  init.camera_resolution = sl::RESOLUTION::HD1200;
  init.depth_mode = sl::DEPTH_MODE::NONE;
  init.coordinate_system = sl::COORDINATE_SYSTEM::IMAGE;
  init.coordinate_units = sl::UNIT::METER;
  // Self-calibration changes the raw rotation at every open; off here and in
  // the wrapper so Describe always reports factory calibration.
  init.camera_disable_self_calib = true;

  sl::Camera camera;
  const sl::ERROR_CODE error = camera.open(init);
  if (error != sl::ERROR_CODE::SUCCESS) {
    return absl::UnavailableError(absl::StrCat("ZED SDK could not open camera ",
                                               serial_number, ": ",
                                               sl::toString(error).c_str()));
  }
  const sl::Transform transform =
      camera.getCameraInformation()
          .camera_configuration.calibration_parameters_raw.stereo_transform;
  camera.close();

  const sl::Translation translation = transform.getTranslation();
  const sl::Orientation orientation = transform.getOrientation();
  const absl::StatusOr<RigidTransform> camera_t_right =
      ZedRawStereoToCameraTSensor({
          .tx = translation.x,
          .ty = translation.y,
          .tz = translation.z,
          .qx = orientation.x,
          .qy = orientation.y,
          .qz = orientation.z,
          .qw = orientation.w,
      });
  if (!camera_t_right.ok()) {
    return camera_t_right.status();
  }
  geometry_msgs::msg::Transform pose;
  pose.translation.x = camera_t_right->tx;
  pose.translation.y = camera_t_right->ty;
  pose.translation.z = camera_t_right->tz;
  pose.rotation.x = camera_t_right->qx;
  pose.rotation.y = camera_t_right->qy;
  pose.rotation.z = camera_t_right->qz;
  pose.rotation.w = camera_t_right->qw;
  return pose;
}

// The wrapper clones each sl::Mat before publishing it, so `stamped` owns its
// pixels and is read here without synchronizing with the grab thread.
absl::StatusOr<Image> ConvertStampedMatToRgb8(
    stereolabs::StampedSlMat& stamped) {
  RawBgrImageView view;
  const uint8_t* pixels = nullptr;
  switch (stamped.mat.getDataType()) {
    case sl::MAT_TYPE::U8_C3:
      view.channels = 3;
      pixels = reinterpret_cast<const uint8_t*>(
          stamped.mat.getPtr<sl::uchar3>(sl::MEM::CPU));
      break;
    case sl::MAT_TYPE::U8_C4:
      view.channels = 4;
      pixels = reinterpret_cast<const uint8_t*>(
          stamped.mat.getPtr<sl::uchar4>(sl::MEM::CPU));
      break;
    default:
      return absl::InvalidArgumentError(
          absl::StrCat("Unsupported sl::MAT_TYPE: ",
                       static_cast<int>(stamped.mat.getDataType())));
  }
  view.width = static_cast<uint32_t>(stamped.mat.getWidth());
  view.height = static_cast<uint32_t>(stamped.mat.getHeight());
  view.step = static_cast<uint32_t>(stamped.mat.getStepBytes());
  view.data =
      absl::MakeConstSpan(pixels, static_cast<size_t>(view.step) * view.height);
  std_msgs::msg::Header header;
  header.stamp = stamped.stamp;
  header.frame_id = stamped.frame_id;
  return ConvertBgrToRgb8(view, header);
}

absl::StatusOr<ImageSnapshot> BuildImageSnapshot(
    std::string topic_name,
    FrameCache<stereolabs::StampedSlMat>::SensorFrame sensor) {
  absl::StatusOr<Image> image = ConvertStampedMatToRgb8(*sensor.frame);
  if (!image.ok()) {
    return image.status();
  }
  ImageSnapshot snapshot;
  snapshot.topic_name = std::move(topic_name);
  snapshot.camera_info = std::move(sensor.info);
  snapshot.image = std::move(*image);
  return snapshot;
}

}  // namespace

AdapterNode::AdapterNode(const DiscoveredCamera& camera, int stream_port)
    : flowstate_common::BaseAdapterNode(
          Serial(camera), {}, DriverType(camera.model),
          rclcpp::NodeOptions().use_intra_process_comms(true)),
      camera_(camera),
      stream_port_(stream_port),
      cache_(IsStereo(camera.model) ? SensorLayout::kStereo
                                    : SensorLayout::kMono) {
  DeclareParameters();
  Subscribe();
  CreateFlowstateServices();
  StartExecutorThread();
}

AdapterNode::~AdapterNode() {
  // Main() uses members of this class, so it must end before they are
  // destroyed. The base class destructor would join too late.
  cache_.RequestStop();
  {
    absl::MutexLock lock(&executor_mutex_);
    if (active_executor_ != nullptr) {
      CancelQuietly(*active_executor_);
    }
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

void AdapterNode::DeclareParameters() {
  DeclareAdapterParameters(*this);
  on_set_handle_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter>& parameters) {
        return ValidateCameraParameters(parameters);
      });
  post_set_handle_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& parameters) {
        PostSetParameters(parameters);
      });
}

void AdapterNode::Subscribe() {
  subscription_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,
                            /*automatically_add_to_executor_with_node=*/false);
  rclcpp::SubscriptionOptions options;
  options.callback_group = subscription_group_;

  const std::string color_topic = flowstate_zed::ColorImageTopic(camera_);
  left_image_sub_ = create_subscription<SlImageAdapter>(
      color_topic, kSubscriptionQueueDepth,
      [this](std::unique_ptr<stereolabs::StampedSlMat> msg) {
        const rclcpp::Time stamp = msg->stamp;
        cache_.OnLeftImage(std::move(msg), stamp,
                           std::chrono::steady_clock::now());
      },
      options);
  color_info_sub_ = create_subscription<CameraInfo>(
      InfoTopic(color_topic), kSubscriptionQueueDepth,
      [this](CameraInfo::UniquePtr msg) { cache_.OnLeftInfo(std::move(msg)); },
      options);
  if (!IsStereo(camera_.model)) return;

  const std::string right_topic = RightImageTopic(camera_);
  right_image_sub_ = create_subscription<SlImageAdapter>(
      right_topic, kSubscriptionQueueDepth,
      [this](std::unique_ptr<stereolabs::StampedSlMat> msg) {
        const rclcpp::Time stamp = msg->stamp;
        cache_.OnRightImage(std::move(msg), stamp);
      },
      options);
  right_info_sub_ = create_subscription<CameraInfo>(
      InfoTopic(right_topic), kSubscriptionQueueDepth,
      [this](CameraInfo::UniquePtr msg) { cache_.OnRightInfo(std::move(msg)); },
      options);
}

std::string AdapterNode::ColorImageTopic() const {
  return flowstate_zed::ColorImageTopic(camera_);
}

absl::Status AdapterNode::Main() {
  if (IsStereo(camera_.model)) {
    // Before the wrapper opens the camera: only one handle can hold it.
    absl::StatusOr<geometry_msgs::msg::Transform> pose =
        ReadRightSensorPose(camera_.serial_number);
    if (!pose.ok()) {
      return pose.status();
    }
    right_pose_ = *pose;
  }

  if (cache_.IsStopRequested() || !rclcpp::ok()) {
    return absl::OkStatus();
  }
  if (absl::Status start_status = StartWrapper(); !start_status.ok()) {
    // Leaves no wrapper thread or wrapper state behind, whichever way the
    // start failed.
    StopWrapper();
    return rclcpp::ok() ? start_status : absl::OkStatus();
  }

  const absl::Status status = RunExecutors();
  StopWrapper();
  if (!status.ok()) {
    return status;
  }
  absl::MutexLock lock(&failure_mutex_);
  return failure_;
}

void AdapterNode::Fail(absl::Status status) {
  RCLCPP_ERROR(get_logger(), "%s. Stopping adapter.",
               std::string(status.message()).c_str());
  {
    absl::MutexLock lock(&failure_mutex_);
    if (failure_.ok()) {
      failure_ = std::move(status);
    }
  }
  cache_.RequestStop();
}

absl::Status AdapterNode::RunExecutors() {
  // Everything below throws once rclcpp is shut down, which can happen while
  // this adapter is still starting.
  try {
    cache_.ResetLivenessClock(std::chrono::steady_clock::now());
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      kServiceExecutorThreads);
    rclcpp::executors::SingleThreadedExecutor sub_executor;
    sub_executor.add_callback_group(subscription_group_,
                                    get_node_base_interface());
    std::atomic<bool> sub_stop{false};

    // Dedicated callback group so a blocking fps restart in PostSetParameters()
    // cannot starve liveness or stop checks.
    timer_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    liveness_timer_ = create_wall_timer(
        kLivenessPollPeriod,
        [this, &executor, &sub_executor, &sub_stop]() {
          if (const std::optional<std::chrono::steady_clock::duration>
                  silent_for = cache_.SilentFor(
                      std::chrono::steady_clock::now(), kLivenessTimeout,
                      kStartupLivenessTimeout)) {
            Fail(absl::DeadlineExceededError(absl::StrCat(
                "No image for ",
                std::chrono::duration_cast<std::chrono::seconds>(*silent_for)
                    .count(),
                " s")));
          }
          if (cache_.IsStopRequested()) {
            sub_stop = true;
            CancelQuietly(executor);
            CancelQuietly(sub_executor);
          }
        },
        timer_group_);
    // The timer's callback refers to the locals above.
    const absl::Cleanup reset_timer = [this]() { liveness_timer_.reset(); };

    executor.add_node(get_node_base_interface());
    {
      absl::MutexLock lock(&drain_mutex_);
      subscriptions_spinning_ = true;
    }
    std::thread sub_thread([this, &sub_executor, &sub_stop]() {
      SpinSubscriptions(sub_executor, sub_stop);
    });
    const absl::Cleanup join_sub_thread = [&sub_executor, &sub_stop,
                                           &sub_thread]() {
      sub_stop = true;
      CancelQuietly(sub_executor);
      sub_thread.join();
    };
    const absl::Cleanup clear_active = [this]() {
      absl::MutexLock lock(&executor_mutex_);
      active_executor_ = nullptr;
    };

    bool should_spin = false;
    {
      absl::MutexLock lock(&executor_mutex_);
      if (!cache_.IsStopRequested()) {
        active_executor_ = &executor;
        should_spin = true;
      }
    }
    if (should_spin) {
      executor.spin();
    }
    return absl::OkStatus();
  } catch (const std::exception& e) {
    if (!rclcpp::ok()) {
      return absl::OkStatus();
    }
    return absl::InternalError(absl::StrCat("Executor failed: ", e.what()));
  }
}

void AdapterNode::SpinSubscriptions(rclcpp::Executor& executor,
                                    const std::atomic<bool>& stop) {
  try {
    while (rclcpp::ok() && !stop) {
      executor.spin_once(kSubExecutorSpinSlice);
      bool drain = false;
      {
        absl::MutexLock lock(&drain_mutex_);
        drain = drain_requested_;
      }
      if (!drain) continue;
      // Each pass takes one message from every subscription that has one, and
      // a subscription queues at most kSubscriptionQueueDepth.
      for (size_t pass = 0; pass <= kSubscriptionQueueDepth; ++pass) {
        executor.spin_some();
      }
      absl::MutexLock lock(&drain_mutex_);
      drain_requested_ = false;
    }
  } catch (const std::exception& e) {
    if (rclcpp::ok()) {
      // Nothing spins the subscriptions any more. End the adapter so that the
      // spawner replaces it.
      Fail(absl::InternalError(
          absl::StrCat("Subscription executor failed: ", e.what())));
    }
  }
  absl::MutexLock lock(&drain_mutex_);
  subscriptions_spinning_ = false;
}

void AdapterNode::DrainSubscriptions() {
  absl::MutexLock lock(&drain_mutex_);
  if (!subscriptions_spinning_) return;
  drain_requested_ = true;
  const auto drained = [this]() ABSL_EXCLUSIVE_LOCKS_REQUIRED(drain_mutex_) {
    return !drain_requested_ || !subscriptions_spinning_;
  };
  if (!drain_mutex_.AwaitWithTimeout(absl::Condition(&drained),
                                     kDrainTimeout)) {
    RCLCPP_WARN(get_logger(), "Subscriptions did not drain within %s",
                absl::FormatDuration(kDrainTimeout).c_str());
  }
  drain_requested_ = false;
}

absl::Status AdapterNode::StartWrapper() {
  // Snapshot adapter parameters before locking wrapper_mutex_ so we preserve
  // the strict lock order NodeParameters::mutex_ -> wrapper_mutex_.
  const CameraSettings settings = ReadCameraSettings(*this);

  absl::MutexLock lock(&wrapper_mutex_);
  if (wrapper_thread_.joinable()) {
    // Assigning to a joinable std::thread ends the process.
    return absl::FailedPreconditionError("Wrapper is already running");
  }
  AutoRangeBound auto_range_bound = AutoRangeBound::kFull;
  {
    absl::MutexLock pending_lock(&pending_mutex_);
    wrapper_accepting_sync_ = false;
    stereo_auto_range_.ResetAutoExposure(settings.auto_exposure);
    auto_range_bound = stereo_auto_range_.bound();
  }

  try {
    wrapper_fps_ = settings.fps;
    const rclcpp::NodeOptions options =
        BuildWrapperOptions(camera_, settings, auto_range_bound, stream_port_);
    auto closed = std::make_shared<absl::Notification>();
    // Notify after the wrapper destructor finishes closing the camera, not when
    // the shared_ptr refcount drops to zero.
    auto notify_closed = [closed](rclcpp::Node* node) {
      delete node;
      closed->Notify();
    };
    if (IsStereo(camera_.model)) {
      wrapper_.reset(new stereolabs::ZedCamera(options), notify_closed);
    } else {
      wrapper_.reset(new stereolabs::ZedCameraOne(options), notify_closed);
    }
    wrapper_closed_ = std::move(closed);
    wrapper_stop_ = false;
    auto wrapper_executor =
        std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    wrapper_executor->add_node(wrapper_->get_node_base_interface());
    // Spawn last so a failure above leaves no thread behind. Moving
    // `wrapper_executor` into the thread ensures it is destroyed on thread
    // exit, before StopWrapper() resets `wrapper_`.
    wrapper_thread_ = std::thread(
        [this, executor = std::move(wrapper_executor),
         wrapper = wrapper_.get()]() { SpinWrapper(*executor, *wrapper); });
    return absl::OkStatus();
  } catch (const std::exception& e) {
    wrapper_.reset();
    wrapper_closed_.reset();
    return absl::InternalError(
        absl::StrCat("Wrapper start failed: ", e.what()));
  }
}

void AdapterNode::SpinWrapper(rclcpp::Executor& executor,
                              rclcpp::Node& wrapper) {
  bool ready = false;
  try {
    while (!wrapper_stop_ && rclcpp::ok()) {
      executor.spin_once(ready ? kWrapperSteadySpinSlice
                               : kWrapperStartupSpinSlice);
      // initNode() runs on this executor, declares parameters, opens the
      // camera, and registers its parameter callback last. Seeing
      // kWrapperFrameRate means initNode() returned; HasFirstFrame() means
      // the camera opened and delivered a valid frame.
      if (ready || !wrapper.has_parameter(std::string(kWrapperFrameRate)) ||
          !cache_.HasFirstFrame()) {
        continue;
      }
      if (DrainPendingSettings(wrapper)) {
        cache_.SetWrapperReady(true);
        ready = true;
      }
    }
  } catch (const std::exception& e) {
    if (rclcpp::ok()) {
      // Nothing spins the wrapper any more. End the adapter so that the
      // spawner replaces it.
      Fail(absl::InternalError(
          absl::StrCat("Wrapper executor failed: ", e.what())));
    }
  }
}

bool AdapterNode::DrainPendingSettings(rclcpp::Node& wrapper) {
  while (!wrapper_stop_ && rclcpp::ok()) {
    std::optional<CameraSettings> pending;
    {
      absl::MutexLock pending_lock(&pending_mutex_);
      if (!pending_settings_) {
        wrapper_accepting_sync_ = true;
        return true;
      }
      pending = std::exchange(pending_settings_, std::nullopt);
    }
    ApplyVideoSettingsToWrapper(wrapper, *pending);
  }
  return false;
}

void AdapterNode::StopWrapper() {
  std::shared_ptr<rclcpp::Node> wrapper;
  std::shared_ptr<absl::Notification> closed;
  {
    absl::MutexLock lock(&wrapper_mutex_);
    wrapper_stop_ = true;
    if (wrapper_thread_.joinable()) {
      wrapper_thread_.join();
    }
    cache_.SetWrapperReady(false);
    {
      absl::MutexLock pending_lock(&pending_mutex_);
      wrapper_accepting_sync_ = false;
      pending_settings_.reset();
    }
    wrapper = std::move(wrapper_);
    closed = std::move(wrapper_closed_);
  }
  // Destroy the wrapper and wait for its destructor outside wrapper_mutex_.
  // During ROS shutdown the wrapper's pre-shutdown callback can hold the last
  // reference while it closes the camera; `closed` fires after ~Node() returns.
  wrapper.reset();
  if (closed != nullptr &&
      !closed->WaitForNotificationWithTimeout(kWrapperCloseTimeout)) {
    RCLCPP_WARN(get_logger(), "Wrapper still closing after %s",
                absl::FormatDuration(kWrapperCloseTimeout).c_str());
  }
}

absl::StatusOr<snapshot_interfaces::srv::Describe::Response>
AdapterNode::BuildDescribeResponse() {
  absl::StatusOr<FrameCache<stereolabs::StampedSlMat>::DescribeData> info =
      cache_.WaitForCameraInfo(kStartupDeadline);
  if (!info.ok()) {
    return info.status();
  }
  snapshot_interfaces::srv::Describe::Response response;
  if (!IsStereo(camera_.model)) {
    response.sensors.push_back(
        BuildSensorInformation(info->left_info, "rgb", ColorImageTopic()));
    return response;
  }
  if (!info->right_info) {
    return absl::InternalError("Right CameraInfo missing for a stereo camera");
  }
  // Order matters: Flowstate numbers sensors from 1 in this order.
  response.sensors.push_back(
      BuildSensorInformation(info->left_info, "left", ColorImageTopic()));
  geometry_msgs::msg::TransformStamped camera_t_right;
  camera_t_right.transform = right_pose_;
  response.sensors.push_back(BuildSensorInformation(
      *info->right_info, "right", RightImageTopic(camera_), camera_t_right));
  return response;
}

absl::StatusOr<snapshot_interfaces::srv::Snapshot::Response>
AdapterNode::BuildSnapshotResponse() {
  absl::StatusOr<FrameCache<stereolabs::StampedSlMat>::SnapshotData> snap =
      cache_.WaitAndTakeSnapshot(kImageDeadline, kStartupDeadline);
  if (!snap.ok()) {
    return snap.status();
  }

  snapshot_interfaces::srv::Snapshot::Response response;
  absl::StatusOr<ImageSnapshot> left =
      BuildImageSnapshot(ColorImageTopic(), std::move(snap->left));
  if (!left.ok()) {
    return left.status();
  }
  response.images.push_back(std::move(*left));
  if (!IsStereo(camera_.model)) {
    return response;
  }
  if (!snap->right) {
    return absl::InternalError("Right frame missing for a stereo camera");
  }

  absl::StatusOr<ImageSnapshot> right =
      BuildImageSnapshot(RightImageTopic(camera_), std::move(*snap->right));
  if (!right.ok()) {
    return right.status();
  }
  response.images.push_back(std::move(*right));
  return response;
}

void AdapterNode::PostSetParameters(
    absl::Span<const rclcpp::Parameter> parameters) {
  const CameraSettings settings = ReadCameraSettings(*this);
  bool restart = false;
  if (HasParameter(parameters, "fps")) {
    absl::MutexLock lock(&wrapper_mutex_);
    restart = !wrapper_ || wrapper_fps_ != settings.fps;
  }
  if (restart) {
    RestartWrapper();
    return;
  }
  SyncWrapperParameters(settings);
}

void AdapterNode::RestartWrapper() {
  // Frame rate is read once at camera open: recreate the wrapper.
  RCLCPP_INFO(get_logger(), "Restarting camera for fps change");
  cache_.BeginRestart();
  StopWrapper();
  // The old wrapper is gone, so every frame it published is queued by now.
  // Work through the queues while the cache still drops frames as
  // pre-restart ones.
  DrainSubscriptions();
  cache_.EndRestart(std::chrono::steady_clock::now());
  if (cache_.IsStopRequested() || !rclcpp::ok()) return;
  if (absl::Status start_status = StartWrapper(); !start_status.ok()) {
    if (rclcpp::ok()) {
      Fail(std::move(start_status));
    } else {
      cache_.RequestStop();
    }
  }
}

void AdapterNode::SyncWrapperParameters(const CameraSettings& settings) {
  absl::MutexLock lock(&wrapper_mutex_);
  {
    absl::MutexLock pending_lock(&pending_mutex_);
    if (!wrapper_ || !wrapper_accepting_sync_) {
      pending_settings_ = settings;
      return;
    }
  }
  ApplyVideoSettingsToWrapper(*wrapper_, settings);
}

void AdapterNode::ApplyVideoSettingsToWrapper(rclcpp::Node& wrapper,
                                              const CameraSettings& settings) {
  AutoRangeBound auto_range_bound = AutoRangeBound::kFull;
  if (IsStereo(camera_.model)) {
    absl::MutexLock pending_lock(&pending_mutex_);
    auto_range_bound =
        stereo_auto_range_.SetAutoExposure(settings.auto_exposure);
  }
  const std::vector<rclcpp::Parameter> desired =
      BuildWrapperVideoParameters(camera_, settings, auto_range_bound);
  try {
    const std::vector<rclcpp::Parameter> changes =
        DiffWrapperParameters(desired, [&wrapper](const std::string& name) {
          return wrapper.get_parameter(name).get_parameter_value();
        });
    if (changes.empty()) return;
    const rcl_interfaces::msg::SetParametersResult result =
        wrapper.set_parameters_atomically(changes);
    if (!result.successful) {
      RCLCPP_ERROR(get_logger(), "Wrapper rejected the video settings: %s",
                   result.reason.c_str());
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(),
                 "Setting the video parameters on the wrapper failed: %s",
                 e.what());
  }
}

}  // namespace flowstate_zed
