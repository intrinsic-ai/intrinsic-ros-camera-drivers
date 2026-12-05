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

#ifndef FLOWSTATE_ZED_FRAME_CACHE_H_
#define FLOWSTATE_ZED_FRAME_CACHE_H_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <utility>

#include "absl/base/thread_annotations.h"
#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/str_cat.h"
#include "absl/synchronization/mutex.h"
#include "absl/time/time.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

namespace flowstate_zed {

// Whether a camera delivers one image per frame or a left and right pair.
enum class SensorLayout {
  kMono,
  kStereo,
};

// Thread-safe cache for raw camera frames, CameraInfo, restart gating, stereo
// timestamp matching, and liveness tracking.
//
// Frames are moved out on snapshot (O(1) pointer move under lock), while a
// monotonic `left_seq_` counter ensures back-to-back snapshots wait for a newer
// frame even if the wall clock steps backward.
//
// Stereo pairing compares ROS message stamps. Freshness uses `left_seq_` and
// liveness uses the steady clock, so a wall-clock step neither stalls snapshots
// nor triggers false silence timeouts.
template <typename FrameT>
class FrameCache {
 public:
  using SteadyTime = std::chrono::steady_clock::time_point;
  using SteadyDuration = std::chrono::steady_clock::duration;

  struct DescribeData {
    sensor_msgs::msg::CameraInfo left_info;
    // Populated for a stereo cache only.
    std::optional<sensor_msgs::msg::CameraInfo> right_info;
  };

  struct SensorFrame {
    std::unique_ptr<FrameT> frame;
    sensor_msgs::msg::CameraInfo info;
  };

  struct SnapshotData {
    SensorFrame left;
    rclcpp::Time stamp;
    // Populated for a stereo cache only.
    std::optional<SensorFrame> right;
  };

  explicit FrameCache(SensorLayout layout)
      : stereo_(layout == SensorLayout::kStereo) {}
  FrameCache(const FrameCache&) = delete;
  FrameCache& operator=(const FrameCache&) = delete;

  // Test hook. `hook` runs each time WaitForCameraInfo() or
  // WaitAndTakeSnapshot() is about to wait, with the cache locked. The cache
  // stays locked until the wait itself releases it, so a call into the cache
  // made after `hook` ran finds that waiter blocked. `hook` must not call into
  // the cache.
  void SetBeforeWaitHookForTesting(std::function<void()> hook) {
    absl::MutexLock lock(&mutex_);
    before_wait_for_testing_ = std::move(hook);
  }

  void OnLeftImage(std::unique_ptr<FrameT> frame, const rclcpp::Time& stamp,
                   SteadyTime received_at) {
    // Destroy any replaced frame after releasing mutex_.
    std::optional<StampedFrame> discarded;
    absl::MutexLock lock(&mutex_);
    if (restarting_) return;
    discarded =
        std::exchange(left_frame_, StampedFrame{std::move(frame), stamp});
    ++left_seq_;
    last_left_received_at_ = received_at;
  }

  void OnRightImage(std::unique_ptr<FrameT> frame, const rclcpp::Time& stamp) {
    std::optional<StampedFrame> discarded;
    absl::MutexLock lock(&mutex_);
    if (restarting_) return;
    discarded =
        std::exchange(right_frame_, StampedFrame{std::move(frame), stamp});
  }

  void OnLeftInfo(std::unique_ptr<sensor_msgs::msg::CameraInfo> info) {
    absl::MutexLock lock(&mutex_);
    left_info_ = std::move(info);
  }

  void OnRightInfo(std::unique_ptr<sensor_msgs::msg::CameraInfo> info) {
    absl::MutexLock lock(&mutex_);
    right_info_ = std::move(info);
  }

  void ResetLivenessClock(SteadyTime now) {
    absl::MutexLock lock(&mutex_);
    last_left_received_at_ = now;
  }

  // Starts a wrapper restart: drops incoming frames until EndRestart(), clears
  // cached frames, resets the post-restart sequence baseline, and preserves
  // CameraInfo so Describe stays responsive.
  void BeginRestart() {
    std::optional<StampedFrame> discarded_left;
    std::optional<StampedFrame> discarded_right;
    absl::MutexLock lock(&mutex_);
    restarting_ = true;
    wrapper_ready_ = false;
    restart_seq_ = left_seq_;
    discarded_left = std::exchange(left_frame_, std::nullopt);
    discarded_right = std::exchange(right_frame_, std::nullopt);
  }

  // Ends a wrapper restart: accepts incoming frames again and restarts the
  // liveness clock at `now`.
  void EndRestart(SteadyTime now) {
    absl::MutexLock lock(&mutex_);
    last_left_received_at_ = now;
    restarting_ = false;
  }

  void SetWrapperReady(bool ready) {
    absl::MutexLock lock(&mutex_);
    wrapper_ready_ = ready;
  }

  // Wakes every waiter. All later waits fail at once.
  void RequestStop() {
    absl::MutexLock lock(&mutex_);
    stop_requested_ = true;
  }

  [[nodiscard]] bool IsStopRequested() const {
    absl::MutexLock lock(&mutex_);
    return stop_requested_;
  }

  // Returns true while a frame (or stamp-matched stereo pair) and the
  // CameraInfo of every sensor are cached. A snapshot moves the frame out, so
  // this is false again until the next frame arrives.
  [[nodiscard]] bool HasFirstFrame() const {
    absl::MutexLock lock(&mutex_);
    if (!left_frame_ || !left_info_) return false;
    if (!stereo_) return true;
    return right_frame_ && right_info_ &&
           left_frame_->stamp == right_frame_->stamp;
  }

  // If no color frame has arrived for more than `stream_timeout` (or
  // `startup_timeout` before the first frame after startup or a restart) while
  // not restarting, returns the elapsed silence duration; otherwise nullopt.
  [[nodiscard]] std::optional<SteadyDuration> SilentFor(
      SteadyTime now, SteadyDuration stream_timeout,
      SteadyDuration startup_timeout) const {
    absl::MutexLock lock(&mutex_);
    if (restarting_ || !last_left_received_at_) return std::nullopt;
    const SteadyDuration limit =
        left_seq_ > restart_seq_ ? stream_timeout : startup_timeout;
    const SteadyDuration elapsed = now - *last_left_received_at_;
    if (elapsed <= limit) return std::nullopt;
    return elapsed;
  }

  // Waits up to `deadline` for CameraInfo of every sensor and returns copies.
  // Fails with DeadlineExceeded on timeout and with Unavailable once a stop is
  // requested. CameraInfo survives a restart, so this does not wait for the
  // wrapper to be ready.
  absl::StatusOr<DescribeData> WaitForCameraInfo(
      absl::Duration deadline) const {
    absl::MutexLock lock(&mutex_);
    const auto has_info = [this]() ABSL_EXCLUSIVE_LOCKS_REQUIRED(mutex_) {
      return stop_requested_ ||
             (left_info_ != nullptr && (!stereo_ || right_info_ != nullptr));
    };
    if (before_wait_for_testing_) before_wait_for_testing_();
    const bool ready =
        mutex_.AwaitWithTimeout(absl::Condition(&has_info), deadline);
    if (stop_requested_) {
      return absl::UnavailableError("Adapter stopping");
    }
    if (!ready) {
      return absl::DeadlineExceededError(absl::StrCat(
          "No CameraInfo within ", absl::FormatDuration(deadline)));
    }
    DescribeData data;
    data.left_info = *left_info_;
    if (stereo_) {
      data.right_info = *right_info_;
    }
    return data;
  }

  // Waits for a frame (or stamp-matched stereo pair) strictly newer than the
  // last frame received before the call, then moves the frame(s) out. Waits up
  // to `image_deadline` if a ready wrapper had already delivered a frame since
  // startup or the last restart, and up to `startup_deadline` otherwise. Fails
  // with DeadlineExceeded on timeout and with Unavailable once a stop is
  // requested.
  absl::StatusOr<SnapshotData> WaitAndTakeSnapshot(
      absl::Duration image_deadline, absl::Duration startup_deadline) {
    absl::MutexLock lock(&mutex_);
    const uint64_t seq_at_call = left_seq_;
    const bool streaming =
        !restarting_ && wrapper_ready_ && left_seq_ > restart_seq_;
    const absl::Duration deadline =
        streaming ? image_deadline : startup_deadline;
    const auto fresh = [this, seq_at_call]()
                           ABSL_EXCLUSIVE_LOCKS_REQUIRED(mutex_) {
                             if (stop_requested_) return true;
                             if (restarting_ || !wrapper_ready_) return false;
                             if (!left_frame_ || !left_info_) return false;
                             if (left_seq_ <= seq_at_call) return false;
                             if (!stereo_) return true;
                             return right_frame_ && right_info_ &&
                                    left_frame_->stamp == right_frame_->stamp;
                           };
    if (before_wait_for_testing_) before_wait_for_testing_();
    const bool ready =
        mutex_.AwaitWithTimeout(absl::Condition(&fresh), deadline);
    if (stop_requested_) {
      return absl::UnavailableError("Adapter stopping");
    }
    if (!ready) {
      return absl::DeadlineExceededError(
          absl::StrCat("No new frame within ", absl::FormatDuration(deadline)));
    }

    SnapshotData out;
    out.stamp = left_frame_->stamp;
    out.left.frame = std::move(left_frame_->frame);
    out.left.info = *left_info_;
    out.left.info.header.stamp = out.stamp;
    left_frame_.reset();
    if (stereo_) {
      SensorFrame right;
      right.frame = std::move(right_frame_->frame);
      right.info = *right_info_;
      right.info.header.stamp = out.stamp;
      out.right = std::move(right);
      right_frame_.reset();
    }
    return out;
  }

 private:
  struct StampedFrame {
    std::unique_ptr<FrameT> frame;
    rclcpp::Time stamp;
  };

  const bool stereo_;
  mutable absl::Mutex mutex_;
  std::optional<StampedFrame> left_frame_ ABSL_GUARDED_BY(mutex_);
  std::optional<StampedFrame> right_frame_ ABSL_GUARDED_BY(mutex_);
  uint64_t left_seq_ ABSL_GUARDED_BY(mutex_) = 0;
  uint64_t restart_seq_ ABSL_GUARDED_BY(mutex_) = 0;
  std::optional<SteadyTime> last_left_received_at_ ABSL_GUARDED_BY(mutex_);
  std::unique_ptr<sensor_msgs::msg::CameraInfo> left_info_
      ABSL_GUARDED_BY(mutex_);
  std::unique_ptr<sensor_msgs::msg::CameraInfo> right_info_
      ABSL_GUARDED_BY(mutex_);
  bool wrapper_ready_ ABSL_GUARDED_BY(mutex_) = false;
  bool restarting_ ABSL_GUARDED_BY(mutex_) = false;
  bool stop_requested_ ABSL_GUARDED_BY(mutex_) = false;
  std::function<void()> before_wait_for_testing_ ABSL_GUARDED_BY(mutex_);
};

}  // namespace flowstate_zed

#endif  // FLOWSTATE_ZED_FRAME_CACHE_H_
