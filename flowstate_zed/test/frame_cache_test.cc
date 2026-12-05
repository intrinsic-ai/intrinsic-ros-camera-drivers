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

#include "flowstate_zed/frame_cache.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/synchronization/notification.h"
#include "absl/time/time.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

namespace flowstate_zed {
namespace {

using ::sensor_msgs::msg::CameraInfo;

struct FakeFrame {
  int id = 0;
};

using Cache = FrameCache<FakeFrame>;

constexpr std::chrono::seconds kTimeout(15);
constexpr std::chrono::seconds kStartupTimeout(60);
// How long the stop tests let a wait run. A wait that the stop wakes returns
// long before this.
constexpr absl::Duration kStopWaitDeadline = absl::Seconds(30);

rclcpp::Time Stamp(int32_t sec) { return rclcpp::Time(sec, 0, RCL_ROS_TIME); }

Cache::SteadyTime Steady(int sec) {
  return Cache::SteadyTime(std::chrono::seconds(sec));
}

std::unique_ptr<FakeFrame> Frame(int id) {
  return std::make_unique<FakeFrame>(FakeFrame{id});
}

std::unique_ptr<CameraInfo> MakeInfo() {
  auto info = std::make_unique<CameraInfo>();
  info->width = 1920;
  info->height = 1200;
  return info;
}

// CameraInfo that names its sensor, so a copy taken from the wrong sensor
// shows.
std::unique_ptr<CameraInfo> MakeInfo(std::string frame_id) {
  std::unique_ptr<CameraInfo> info = MakeInfo();
  info->header.frame_id = std::move(frame_id);
  return info;
}

// Feeds a cache from a second thread for as long as it lives, so a wait that
// starts at any moment is followed by a newer frame. Frame n has id n and a
// left stamp of n seconds; its right frame is stamped `right_lag` seconds
// earlier.
class FrameProducer {
 public:
  FrameProducer(Cache& cache, int first_id, SensorLayout layout,
                int right_lag = 0)
      : thread_([this, &cache, first_id, layout, right_lag]() {
          for (int id = first_id; !stop_; ++id) {
            cache.OnLeftImage(Frame(id), Stamp(id), Steady(id));
            if (layout == SensorLayout::kStereo) {
              cache.OnRightImage(Frame(id), Stamp(id - right_lag));
            }
            ++frames_;
            std::this_thread::yield();
          }
        }) {}
  ~FrameProducer() {
    stop_ = true;
    thread_.join();
  }
  FrameProducer(const FrameProducer&) = delete;
  FrameProducer& operator=(const FrameProducer&) = delete;

  // Number of frames (or stereo pairs) fed so far.
  int frames() const { return frames_; }

 private:
  std::atomic<bool> stop_{false};
  std::atomic<int> frames_{0};
  std::thread thread_;
};

TEST(FrameCacheTest, StartupWaitUsesStartupDeadlineUntilFirstFrame) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());
  cache.SetWrapperReady(true);

  const absl::StatusOr<Cache::SnapshotData> snap =
      cache.WaitAndTakeSnapshot(absl::Milliseconds(30), absl::Milliseconds(60));
  EXPECT_EQ(snap.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_NE(std::string(snap.status().message()).find("60ms"),
            std::string::npos)
      << snap.status();
}

TEST(FrameCacheTest, MonoSnapshotRejectsAlreadySeenFrame) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(1));
  EXPECT_TRUE(cache.HasFirstFrame());
  cache.SetWrapperReady(true);

  const absl::StatusOr<Cache::SnapshotData> snap =
      cache.WaitAndTakeSnapshot(absl::Milliseconds(30), absl::Seconds(5));
  EXPECT_EQ(snap.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_NE(std::string(snap.status().message()).find("30ms"),
            std::string::npos)
      << snap.status();
}

TEST(FrameCacheTest, MonoSnapshotTakesAFrameNewerThanTheLastOneSeen) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(1));
  EXPECT_TRUE(cache.HasFirstFrame());
  cache.SetWrapperReady(true);

  absl::StatusOr<Cache::SnapshotData> snap;
  {
    const FrameProducer producer(cache, /*first_id=*/100, SensorLayout::kMono);
    snap = cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
  }

  ASSERT_TRUE(snap.ok()) << snap.status();
  EXPECT_GE(snap->left.frame->id, 100);
  EXPECT_EQ(snap->stamp, Stamp(snap->left.frame->id));
  EXPECT_EQ(snap->left.info.width, 1920u);
  EXPECT_EQ(snap->left.info.height, 1200u);
  EXPECT_EQ(rclcpp::Time(snap->left.info.header.stamp, RCL_ROS_TIME),
            snap->stamp);
  EXPECT_FALSE(snap->right.has_value());
}

TEST(FrameCacheTest, SnapshotStartedBeforeTheWrapperIsReadyWaitsForANewFrame) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(1));

  std::atomic<bool> started{false};
  std::future<absl::StatusOr<Cache::SnapshotData>> pending =
      std::async(std::launch::async, [&cache, &started]() {
        started = true;
        return cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
      });
  while (!started) std::this_thread::yield();
  // Nothing can end the wait before the wrapper is ready. This also gives the
  // call time to block.
  EXPECT_EQ(pending.wait_for(std::chrono::milliseconds(50)),
            std::future_status::timeout);

  // Frame 1 arrived before the call, so becoming ready does not end the wait.
  cache.SetWrapperReady(true);
  EXPECT_EQ(pending.wait_for(std::chrono::milliseconds(50)),
            std::future_status::timeout);

  int last_id = 1;
  while (pending.wait_for(std::chrono::milliseconds(5)) !=
         std::future_status::ready) {
    ++last_id;
    cache.OnLeftImage(Frame(last_id), Stamp(last_id), Steady(last_id));
  }
  const absl::StatusOr<Cache::SnapshotData> snap = pending.get();
  ASSERT_TRUE(snap.ok()) << snap.status();
  EXPECT_GE(snap->left.frame->id, 2);
}

TEST(FrameCacheTest, SnapshotWaitsForTheWrapperToBeReadyDespiteANewFrame) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());

  std::atomic<bool> started{false};
  std::future<absl::StatusOr<Cache::SnapshotData>> pending =
      std::async(std::launch::async, [&cache, &started]() {
        started = true;
        return cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
      });
  while (!started) std::this_thread::yield();

  // A frame newer than the call does not end the wait while the wrapper is
  // not ready.
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(1));
  EXPECT_EQ(pending.wait_for(std::chrono::milliseconds(50)),
            std::future_status::timeout);

  cache.SetWrapperReady(true);
  int last_id = 1;
  while (pending.wait_for(std::chrono::milliseconds(5)) !=
         std::future_status::ready) {
    ++last_id;
    cache.OnLeftImage(Frame(last_id), Stamp(last_id), Steady(last_id));
  }
  const absl::StatusOr<Cache::SnapshotData> snap = pending.get();
  ASSERT_TRUE(snap.ok()) << snap.status();
  EXPECT_GE(snap->left.frame->id, 1);
}

TEST(FrameCacheTest, MonoFrameWithoutCameraInfoIsNotReturned) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(1));
  EXPECT_FALSE(cache.HasFirstFrame());
  cache.SetWrapperReady(true);

  absl::StatusOr<Cache::SnapshotData> snap;
  int frames_during_wait = 0;
  {
    const FrameProducer producer(cache, /*first_id=*/100, SensorLayout::kMono);
    const int frames_before = producer.frames();
    snap = cache.WaitAndTakeSnapshot(absl::Milliseconds(50),
                                     absl::Milliseconds(50));
    frames_during_wait = producer.frames() - frames_before;
  }
  EXPECT_EQ(snap.status().code(), absl::StatusCode::kDeadlineExceeded);
  // New frames arrived, so only the missing CameraInfo held the wait back.
  EXPECT_GT(frames_during_wait, 0);
}

TEST(FrameCacheTest, StereoPairWithoutRightCameraInfoIsNotReturned) {
  Cache cache(SensorLayout::kStereo);
  cache.OnLeftInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(1));
  cache.OnRightImage(Frame(1), Stamp(1));
  EXPECT_FALSE(cache.HasFirstFrame());
  cache.SetWrapperReady(true);

  absl::StatusOr<Cache::SnapshotData> snap;
  int frames_during_wait = 0;
  {
    const FrameProducer producer(cache, /*first_id=*/100,
                                 SensorLayout::kStereo);
    const int frames_before = producer.frames();
    snap = cache.WaitAndTakeSnapshot(absl::Milliseconds(50),
                                     absl::Milliseconds(50));
    frames_during_wait = producer.frames() - frames_before;
  }
  EXPECT_EQ(snap.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_GT(frames_during_wait, 0);
}

TEST(FrameCacheTest, BackToBackSnapshotWaitsForANewerFrameAndHandlesClockStep) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());
  cache.SetWrapperReady(true);
  // Feed one frame at a time until the snapshot returns, so that no frame
  // follows the one it takes.
  std::future<absl::StatusOr<Cache::SnapshotData>> first =
      std::async(std::launch::async, [&cache]() {
        return cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
      });
  int last_id = 100;
  while (first.wait_for(std::chrono::milliseconds(5)) !=
         std::future_status::ready) {
    ++last_id;
    cache.OnLeftImage(Frame(last_id), Stamp(last_id), Steady(last_id));
  }
  const absl::StatusOr<Cache::SnapshotData> snap = first.get();
  ASSERT_TRUE(snap.ok()) << snap.status();
  ASSERT_EQ(snap->left.frame->id, last_id);
  EXPECT_FALSE(cache.HasFirstFrame());

  // The frame was moved out, but the cache still tracks its sequence number:
  // the next call uses the image deadline, not the startup deadline.
  const absl::StatusOr<Cache::SnapshotData> empty_wait =
      cache.WaitAndTakeSnapshot(absl::Milliseconds(30), absl::Seconds(5));
  EXPECT_EQ(empty_wait.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_NE(std::string(empty_wait.status().message()).find("30ms"),
            std::string::npos)
      << empty_wait.status();

  // Even if the ROS clock steps backward, a newer frame still wakes the next
  // snapshot.
  std::future<absl::StatusOr<Cache::SnapshotData>> second =
      std::async(std::launch::async, [&cache]() {
        return cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
      });
  int next_id = last_id;
  while (second.wait_for(std::chrono::milliseconds(5)) !=
         std::future_status::ready) {
    ++next_id;
    cache.OnLeftImage(Frame(next_id), Stamp(1), Steady(next_id));
  }
  const absl::StatusOr<Cache::SnapshotData> after_step = second.get();
  ASSERT_TRUE(after_step.ok()) << after_step.status();
  EXPECT_GT(after_step->left.frame->id, last_id);
  EXPECT_EQ(after_step->stamp, Stamp(1));
}

TEST(FrameCacheTest, StereoSnapshotRejectsMismatchedStamps) {
  Cache cache(SensorLayout::kStereo);
  cache.OnLeftInfo(MakeInfo());
  cache.OnRightInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(10), Steady(10));
  cache.OnRightImage(Frame(1), Stamp(9));
  EXPECT_FALSE(cache.HasFirstFrame());
  cache.SetWrapperReady(true);

  absl::StatusOr<Cache::SnapshotData> snap;
  {
    const FrameProducer producer(cache, /*first_id=*/100, SensorLayout::kStereo,
                                 /*right_lag=*/1);
    snap = cache.WaitAndTakeSnapshot(absl::Milliseconds(50),
                                     absl::Milliseconds(50));
  }
  EXPECT_EQ(snap.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_FALSE(cache.HasFirstFrame());
}

TEST(FrameCacheTest, StereoSnapshotReturnsAMatchedPairStampedAlike) {
  Cache cache(SensorLayout::kStereo);
  cache.OnLeftInfo(MakeInfo("left_optical"));
  cache.OnRightInfo(MakeInfo("right_optical"));
  cache.SetWrapperReady(true);

  absl::StatusOr<Cache::SnapshotData> snap;
  {
    const FrameProducer producer(cache, /*first_id=*/100,
                                 SensorLayout::kStereo);
    snap = cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
  }

  ASSERT_TRUE(snap.ok()) << snap.status();
  ASSERT_TRUE(snap->right.has_value());
  ASSERT_NE(snap->right->frame, nullptr);
  EXPECT_EQ(snap->left.frame->id, snap->right->frame->id);
  EXPECT_EQ(snap->stamp, Stamp(snap->left.frame->id));
  EXPECT_EQ(snap->left.info.header.frame_id, "left_optical");
  EXPECT_EQ(snap->left.info.width, 1920u);
  EXPECT_EQ(snap->right->info.header.frame_id, "right_optical");
  EXPECT_EQ(snap->right->info.width, 1920u);
  EXPECT_EQ(rclcpp::Time(snap->left.info.header.stamp, RCL_ROS_TIME),
            snap->stamp);
  EXPECT_EQ(rclcpp::Time(snap->right->info.header.stamp, RCL_ROS_TIME),
            snap->stamp);
}

TEST(FrameCacheTest, DescribeNeedsBothInfosOfAStereoCamera) {
  Cache cache(SensorLayout::kStereo);
  cache.OnLeftInfo(MakeInfo());
  EXPECT_EQ(cache.WaitForCameraInfo(absl::Milliseconds(30)).status().code(),
            absl::StatusCode::kDeadlineExceeded);

  cache.OnRightInfo(MakeInfo());
  const absl::StatusOr<Cache::DescribeData> info =
      cache.WaitForCameraInfo(absl::Milliseconds(30));
  ASSERT_TRUE(info.ok()) << info.status();
  ASSERT_TRUE(info->right_info.has_value());
  EXPECT_EQ(info->right_info->width, 1920u);
  EXPECT_EQ(info->right_info->height, 1200u);
}

TEST(FrameCacheTest, RestartDropsStaleFramesAndPreservesCameraInfo) {
  Cache cache(SensorLayout::kMono);
  cache.OnLeftInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(10), Steady(10));
  cache.SetWrapperReady(true);

  cache.BeginRestart();
  EXPECT_FALSE(cache.HasFirstFrame());
  // CameraInfo remains available for Describe during the restart.
  const absl::StatusOr<Cache::DescribeData> info =
      cache.WaitForCameraInfo(absl::Milliseconds(50));
  ASSERT_TRUE(info.ok()) << info.status();
  EXPECT_EQ(info->left_info.width, 1920u);
  EXPECT_FALSE(info->right_info.has_value());

  // A frame of the old wrapper that was still queued arrives during the
  // restart and is dropped.
  cache.OnLeftImage(Frame(2), Stamp(15), Steady(15));
  EXPECT_FALSE(cache.HasFirstFrame());

  // After EndRestart(), startup_deadline applies again until the new wrapper
  // delivers a frame and marks itself ready.
  cache.EndRestart(Steady(16));
  const absl::StatusOr<Cache::SnapshotData> before_frame =
      cache.WaitAndTakeSnapshot(absl::Milliseconds(30), absl::Milliseconds(60));
  EXPECT_EQ(before_frame.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_NE(std::string(before_frame.status().message()).find("60ms"),
            std::string::npos)
      << before_frame.status();

  // The first frame of the new wrapper is accepted (even with an earlier stamp)
  // and held back until the new wrapper is ready.
  cache.OnLeftImage(Frame(3), Stamp(5), Steady(16));
  EXPECT_TRUE(cache.HasFirstFrame());
  const absl::StatusOr<Cache::SnapshotData> before_ready =
      cache.WaitAndTakeSnapshot(absl::Milliseconds(30), absl::Milliseconds(60));
  EXPECT_EQ(before_ready.status().code(), absl::StatusCode::kDeadlineExceeded);
  EXPECT_NE(std::string(before_ready.status().message()).find("60ms"),
            std::string::npos)
      << before_ready.status();

  cache.SetWrapperReady(true);
  absl::StatusOr<Cache::SnapshotData> snap;
  {
    const FrameProducer producer(cache, /*first_id=*/100, SensorLayout::kMono);
    snap = cache.WaitAndTakeSnapshot(absl::Seconds(30), absl::Seconds(30));
  }
  ASSERT_TRUE(snap.ok()) << snap.status();
  EXPECT_GE(snap->left.frame->id, 100);
}

TEST(FrameCacheTest, RequestStopWakesABlockedCameraInfoWait) {
  Cache cache(SensorLayout::kMono);
  absl::Notification about_to_wait;
  cache.SetBeforeWaitHookForTesting(
      [&about_to_wait]() { about_to_wait.Notify(); });
  // RequestStop() needs the cache lock, which the wait gives up only when it
  // blocks. So the stop finds the wait blocked and has to wake it. If the hook
  // never ran, the stopper would give up at the deadline and the test fail.
  std::thread stopper([&cache, &about_to_wait]() {
    about_to_wait.WaitForNotificationWithTimeout(kStopWaitDeadline);
    cache.RequestStop();
  });

  const std::chrono::steady_clock::time_point start =
      std::chrono::steady_clock::now();
  const absl::StatusOr<Cache::DescribeData> info =
      cache.WaitForCameraInfo(kStopWaitDeadline);
  const absl::Duration waited =
      absl::FromChrono(std::chrono::steady_clock::now() - start);
  stopper.join();

  // A wait that ran into its deadline reports the stop as well, so the status
  // alone does not show that the stop woke it.
  EXPECT_LT(waited, kStopWaitDeadline);
  EXPECT_EQ(info.status().code(), absl::StatusCode::kUnavailable);
  EXPECT_EQ(info.status().message(), "Adapter stopping");
  EXPECT_TRUE(cache.IsStopRequested());
}

TEST(FrameCacheTest, RequestStopWakesABlockedSnapshotWait) {
  Cache cache(SensorLayout::kMono);
  absl::Notification about_to_wait;
  cache.SetBeforeWaitHookForTesting(
      [&about_to_wait]() { about_to_wait.Notify(); });
  std::thread stopper([&cache, &about_to_wait]() {
    about_to_wait.WaitForNotificationWithTimeout(kStopWaitDeadline);
    cache.RequestStop();
  });

  const std::chrono::steady_clock::time_point start =
      std::chrono::steady_clock::now();
  const absl::StatusOr<Cache::SnapshotData> snap =
      cache.WaitAndTakeSnapshot(kStopWaitDeadline, kStopWaitDeadline);
  const absl::Duration waited =
      absl::FromChrono(std::chrono::steady_clock::now() - start);
  stopper.join();

  EXPECT_LT(waited, kStopWaitDeadline);
  EXPECT_EQ(snap.status().code(), absl::StatusCode::kUnavailable);
  EXPECT_EQ(snap.status().message(), "Adapter stopping");
}

TEST(FrameCacheTest, StereoRestartClearsAndDropsRightFrames) {
  Cache cache(SensorLayout::kStereo);
  cache.OnLeftInfo(MakeInfo());
  cache.OnRightInfo(MakeInfo());
  cache.OnLeftImage(Frame(1), Stamp(10), Steady(10));
  cache.OnRightImage(Frame(1), Stamp(10));
  ASSERT_TRUE(cache.HasFirstFrame());

  cache.BeginRestart();
  // Stale right frame arriving during restart is dropped.
  cache.OnRightImage(Frame(2), Stamp(10));
  cache.EndRestart(Steady(11));

  // If BeginRestart() failed to clear right_frame_ or OnRightImage() accepted
  // the stale right frame during restart, a matching left frame alone would
  // wrongly form a pair.
  cache.OnLeftImage(Frame(3), Stamp(10), Steady(11));
  EXPECT_FALSE(cache.HasFirstFrame());

  cache.OnRightImage(Frame(3), Stamp(10));
  EXPECT_TRUE(cache.HasFirstFrame());
}

TEST(FrameCacheTest, LivenessClockDetectsSilence) {
  Cache cache(SensorLayout::kMono);
  // The clock does not run before it is reset.
  EXPECT_EQ(cache.SilentFor(Steady(1000), kTimeout, kStartupTimeout),
            std::nullopt);

  // Before the first frame arrives, the startup timeout applies.
  cache.ResetLivenessClock(Steady(100));
  EXPECT_EQ(cache.SilentFor(Steady(116), kTimeout, kStartupTimeout),
            std::nullopt);
  EXPECT_EQ(cache.SilentFor(Steady(160), kTimeout, kStartupTimeout),
            std::nullopt);
  EXPECT_EQ(cache.SilentFor(Steady(161), kTimeout, kStartupTimeout),
            std::chrono::seconds(61));

  // Once a frame arrives, the shorter streaming timeout applies.
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(110));
  EXPECT_EQ(cache.SilentFor(Steady(125), kTimeout, kStartupTimeout),
            std::nullopt);
  EXPECT_EQ(cache.SilentFor(Steady(126), kTimeout, kStartupTimeout),
            std::chrono::seconds(16));
}

TEST(FrameCacheTest, LivenessClockPausesDuringARestart) {
  Cache cache(SensorLayout::kMono);
  cache.ResetLivenessClock(Steady(100));
  cache.OnLeftImage(Frame(1), Stamp(1), Steady(100));

  cache.BeginRestart();
  EXPECT_EQ(cache.SilentFor(Steady(200), kTimeout, kStartupTimeout),
            std::nullopt);

  // After a restart, the startup timeout applies again until a new frame lands.
  cache.EndRestart(Steady(200));
  EXPECT_EQ(cache.SilentFor(Steady(216), kTimeout, kStartupTimeout),
            std::nullopt);
  EXPECT_EQ(cache.SilentFor(Steady(260), kTimeout, kStartupTimeout),
            std::nullopt);
  EXPECT_EQ(cache.SilentFor(Steady(261), kTimeout, kStartupTimeout),
            std::chrono::seconds(61));

  cache.OnLeftImage(Frame(2), Stamp(2), Steady(210));
  EXPECT_EQ(cache.SilentFor(Steady(225), kTimeout, kStartupTimeout),
            std::nullopt);
  EXPECT_EQ(cache.SilentFor(Steady(226), kTimeout, kStartupTimeout),
            std::chrono::seconds(16));
}

}  // namespace
}  // namespace flowstate_zed
