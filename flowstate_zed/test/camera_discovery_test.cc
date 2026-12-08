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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace flowstate_zed {
namespace {

using Delays = std::vector<std::chrono::milliseconds>;

constexpr SettleConfig kConfig{.max_attempts = 5,
                               .settle_delay = std::chrono::milliseconds(1000),
                               .retry_delay = std::chrono::milliseconds(2000)};

DiscoveredCamera MakeCamera(uint32_t serial_number) {
  return {.serial_number = serial_number, .model = CameraModel::kZedXNano};
}

std::vector<uint32_t> Serials(const std::vector<DiscoveredCamera>& cameras) {
  std::vector<uint32_t> serials;
  for (const DiscoveredCamera& camera : cameras) {
    serials.push_back(camera.serial_number);
  }
  return serials;
}

// Drives SettleDevices() through a scripted list of passes and records what it
// did. Passes beyond the script repeat the last one.
struct SettleRun {
  std::vector<DiscoveredCamera> result;
  int passes = 0;
  int reboots = 0;
  Delays sleeps;
};

// `reset_starts` is what the reset callback reports back.
SettleRun RunSettle(const std::vector<DiscoveryPass>& script,
                    bool reset_starts = true) {
  SettleRun run;
  const auto enumerate = [&](int attempt) {
    ++run.passes;
    const size_t index =
        std::min(static_cast<size_t>(attempt), script.size() - 1);
    return script[index];
  };
  const auto reboot = [&]() {
    ++run.reboots;
    return reset_starts;
  };
  const auto sleep = [&](std::chrono::milliseconds delay) {
    run.sleeps.push_back(delay);
    return true;
  };
  const auto is_ok = []() { return true; };
  run.result = SettleDevices({.enumerate_pass = enumerate,
                              .reboot_gmsl = reboot,
                              .sleep_while_ok = sleep,
                              .is_ok = is_ok},
                             kConfig);
  return run;
}

TEST(CameraDiscoveryTest, ModelHelpersCoverEveryModel) {
  EXPECT_EQ(DriverType(CameraModel::kZedX), "zed_x");
  EXPECT_EQ(WrapperModel(CameraModel::kZedX), "zedx");
  EXPECT_TRUE(IsStereo(CameraModel::kZedX));

  EXPECT_EQ(DriverType(CameraModel::kZedXMini), "zed_x_mini");
  EXPECT_EQ(WrapperModel(CameraModel::kZedXMini), "zedxm");
  EXPECT_TRUE(IsStereo(CameraModel::kZedXMini));

  EXPECT_EQ(DriverType(CameraModel::kZedXNano), "zed_x_nano");
  EXPECT_EQ(WrapperModel(CameraModel::kZedXNano), "zedxnano");
  EXPECT_TRUE(IsStereo(CameraModel::kZedXNano));

  EXPECT_EQ(DriverType(CameraModel::kZedXOneGs), "zed_x_one_gs");
  EXPECT_EQ(WrapperModel(CameraModel::kZedXOneGs), "zedxonegs");
  EXPECT_FALSE(IsStereo(CameraModel::kZedXOneGs));

  EXPECT_EQ(DriverType(CameraModel::kUnsupported), "");
  EXPECT_EQ(WrapperModel(CameraModel::kUnsupported), "");
  EXPECT_FALSE(IsStereo(CameraModel::kUnsupported));
}

TEST(CameraDiscoveryTest, SerialIsTheDecimalSerialNumber) {
  EXPECT_EQ(
      Serial({.serial_number = 301985430, .model = CameraModel::kZedXOneGs}),
      "301985430");
}

TEST(CameraDiscoveryTest, CollectSupportedDeduplicatesAndSkipsUnsupported) {
  const std::vector<RawDevice> raw = {
      {10, CameraModel::kZedXNano, true},
      {10, CameraModel::kZedXNano, true},
      {20, CameraModel::kUnsupported, false},
      {30, CameraModel::kZedXOneGs, true},
  };
  const DiscoveryPass pass = CollectSupportedDevices(raw);
  ASSERT_EQ(Serials(pass.cameras), (std::vector<uint32_t>{10, 30}));
  EXPECT_EQ(pass.cameras[0].model, CameraModel::kZedXNano);
  EXPECT_EQ(pass.cameras[1].model, CameraModel::kZedXOneGs);
  EXPECT_FALSE(pass.any_unavailable);
}

TEST(CameraDiscoveryTest, CollectSupportedKeepsAndFlagsUnavailableCamera) {
  const std::vector<RawDevice> raw = {
      {10, CameraModel::kZedXNano, true},
      {30, CameraModel::kZedXOneGs, false},
  };
  const DiscoveryPass pass = CollectSupportedDevices(raw);
  EXPECT_EQ(Serials(pass.cameras), (std::vector<uint32_t>{10, 30}));
  EXPECT_TRUE(pass.any_unavailable);
}

TEST(CameraDiscoveryTest, CollectSupportedDropsAndFlagsSerialZero) {
  const std::vector<RawDevice> raw = {
      {0, CameraModel::kZedXNano, true},
      {10, CameraModel::kZedXNano, true},
  };
  const DiscoveryPass pass = CollectSupportedDevices(raw);
  EXPECT_EQ(Serials(pass.cameras), (std::vector<uint32_t>{10}));
  EXPECT_TRUE(pass.any_unavailable);
}

TEST(CameraDiscoveryTest, SettleDevicesConfirmsTwoStablePasses) {
  const SettleRun run = RunSettle({{{MakeCamera(1)}, false}});

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1}));
  EXPECT_EQ(run.passes, 2);
  EXPECT_EQ(run.reboots, 0);
  EXPECT_EQ(run.sleeps, (Delays{kConfig.settle_delay}));
}

TEST(CameraDiscoveryTest, SettleDevicesWaitsForTheCameraCountToRepeat) {
  const SettleRun run = RunSettle({
      {{MakeCamera(1)}, false},
      {{MakeCamera(1), MakeCamera(2)}, false},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1, 2}));
  EXPECT_EQ(run.passes, 3);
  EXPECT_EQ(run.reboots, 0);
}

TEST(CameraDiscoveryTest, SettleDevicesReturnsTheSmallerSettledPass) {
  // A camera seen in pass 0 is gone in passes 1 and 2. The settled pass wins
  // over the larger pass that the fallback still holds.
  const SettleRun run = RunSettle({
      {{MakeCamera(1), MakeCamera(2)}, false},
      {{MakeCamera(1)}, false},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1}));
  EXPECT_EQ(run.passes, 3);
  EXPECT_EQ(run.reboots, 0);
}

TEST(CameraDiscoveryTest, SettleDevicesDropsDeadCameraAfterReboot) {
  // Pass 0 sees two cameras, one of them unavailable, and triggers the reset.
  // Passes 1 and 2 settle on the one camera that came back.
  const SettleRun run = RunSettle({
      {{MakeCamera(1), MakeCamera(2)}, true},
      {{MakeCamera(1)}, false},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1}));
  EXPECT_EQ(run.reboots, 1);
  EXPECT_EQ(run.sleeps, (Delays{kConfig.retry_delay, kConfig.settle_delay}));
}

TEST(CameraDiscoveryTest, SettleDevicesRebootsOnlyOnce) {
  const SettleRun run = RunSettle({{{MakeCamera(1)}, true}});

  EXPECT_EQ(run.passes, kConfig.max_attempts);
  EXPECT_EQ(run.reboots, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesFallbackForgetsPassesBeforeTheReboot) {
  // Nothing comes back after the reset: the two cameras seen before it must
  // not be reported.
  const SettleRun run = RunSettle({
      {{MakeCamera(1), MakeCamera(2)}, true},
      {},
  });

  EXPECT_TRUE(run.result.empty());
  EXPECT_EQ(run.passes, kConfig.max_attempts);
}

TEST(CameraDiscoveryTest, SettleDevicesFallbackKeepsPassesIfNoResetStarted) {
  // The reset callback reports that it did not start a reset, so the two
  // cameras seen before it are still the best answer.
  const SettleRun run = RunSettle(
      {
          {{MakeCamera(1), MakeCamera(2)}, true},
          {},
      },
      /*reset_starts=*/false);

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1, 2}));
  EXPECT_EQ(run.passes, kConfig.max_attempts);
  EXPECT_EQ(run.reboots, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesFallbackPrefersTheLatestOfEqualPasses) {
  // Every pass after the reset has one unavailable camera, a different one
  // each time. The last pass wins.
  const SettleRun run = RunSettle({
      {},
      {{MakeCamera(1)}, true},
      {{MakeCamera(2)}, true},
      {{MakeCamera(3)}, true},
      {{MakeCamera(4)}, true},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{4}));
  EXPECT_EQ(run.passes, kConfig.max_attempts);
}

TEST(CameraDiscoveryTest, SettleDevicesFallbackPrefersAnAllAvailablePass) {
  // After the reset the passes never repeat a count, so the attempts run out.
  // The single all-available pass wins over the larger ones that had an
  // unavailable camera.
  const SettleRun run = RunSettle({
      {},
      {{MakeCamera(1), MakeCamera(2), MakeCamera(3)}, true},
      {{MakeCamera(1)}, false},
      {{MakeCamera(1), MakeCamera(2)}, true},
      {{MakeCamera(1), MakeCamera(2)}, true},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1}));
  EXPECT_EQ(run.passes, kConfig.max_attempts);
  EXPECT_EQ(run.reboots, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesFallbackKeepsUnavailableCameras) {
  const SettleRun run = RunSettle({
      {},
      {{MakeCamera(1), MakeCamera(2)}, true},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1, 2}));
}

TEST(CameraDiscoveryTest, SettleDevicesFallbackPicksLargestPassOfSameQuality) {
  const SettleRun ready_run = RunSettle({
      {{MakeCamera(1)}, false},
      {{MakeCamera(1), MakeCamera(2), MakeCamera(3)}, false},
      {{MakeCamera(1), MakeCamera(2)}, false},
      {{MakeCamera(1)}, false},
      {{MakeCamera(1), MakeCamera(2)}, false},
  });
  EXPECT_EQ(Serials(ready_run.result), (std::vector<uint32_t>{1, 2, 3}));
  EXPECT_EQ(ready_run.reboots, 0);

  const SettleRun unready_run = RunSettle({
      {},
      {{MakeCamera(1)}, true},
      {{MakeCamera(1), MakeCamera(2), MakeCamera(3)}, true},
      {{MakeCamera(1), MakeCamera(2)}, true},
      {{MakeCamera(1)}, true},
  });
  EXPECT_EQ(Serials(unready_run.result), (std::vector<uint32_t>{1, 2, 3}));
  EXPECT_EQ(unready_run.reboots, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesUnreadyPassResetsStabilityCount) {
  // Pass 0 triggers the one reboot. Pass 1 sees {1} ready, pass 2 sees {1}
  // unavailable (must clear stability count), so passes 3 and 4 are both
  // needed to confirm {1}.
  const SettleRun run = RunSettle({
      {},
      {{MakeCamera(1)}, false},
      {{MakeCamera(1)}, true},
      {{MakeCamera(1)}, false},
      {{MakeCamera(1)}, false},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1}));
  EXPECT_EQ(run.passes, 5);
  EXPECT_EQ(run.reboots, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesRebootResetsFallbackAvailabilityBias) {
  // Pass 0 is all-available, pass 1 triggers a reboot. After the reboot only
  // unavailable passes appear, so the fallback must accept them instead of
  // keeping the pre-reboot all-available bias.
  const SettleRun run = RunSettle({
      {{MakeCamera(1)}, false},
      {{MakeCamera(1)}, true},
      {{MakeCamera(1), MakeCamera(2)}, true},
  });

  EXPECT_EQ(Serials(run.result), (std::vector<uint32_t>{1, 2}));
  EXPECT_EQ(run.passes, kConfig.max_attempts);
  EXPECT_EQ(run.reboots, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesDoesNotRebootAfterTheLastAttempt) {
  int reboots = 0;
  const SettleConfig one_attempt{.max_attempts = 1};
  const auto enumerate = [](int) {
    return DiscoveryPass{{MakeCamera(1)}, true};
  };
  const auto reboot = [&]() {
    ++reboots;
    return true;
  };
  const auto sleep = [](std::chrono::milliseconds) { return true; };
  const auto is_ok = []() { return true; };
  const std::vector<DiscoveredCamera> result =
      SettleDevices({.enumerate_pass = enumerate,
                     .reboot_gmsl = reboot,
                     .sleep_while_ok = sleep,
                     .is_ok = is_ok},
                    one_attempt);

  EXPECT_EQ(Serials(result), (std::vector<uint32_t>{1}));
  EXPECT_EQ(reboots, 0);
}

TEST(CameraDiscoveryTest, SettleDevicesDiscardsPassWhenNoLongerOk) {
  bool ok = true;
  int reboots = 0;
  const auto enumerate = [&](int) {
    ok = false;
    return DiscoveryPass{{MakeCamera(1)}, true};
  };
  const auto reboot = [&]() {
    ++reboots;
    return true;
  };
  const auto sleep = [](std::chrono::milliseconds) { return true; };
  const auto is_ok = [&]() { return ok; };
  const std::vector<DiscoveredCamera> result =
      SettleDevices({.enumerate_pass = enumerate,
                     .reboot_gmsl = reboot,
                     .sleep_while_ok = sleep,
                     .is_ok = is_ok},
                    kConfig);

  EXPECT_TRUE(result.empty());
  EXPECT_EQ(reboots, 0);
}

TEST(CameraDiscoveryTest, SettleDevicesDiscardsASettledPassWhenNoLongerOk) {
  // The second pass would confirm the first, but shutdown begins while it is
  // being enumerated.
  bool ok = true;
  int passes = 0;
  const auto enumerate = [&](int) {
    if (++passes == 2) ok = false;
    return DiscoveryPass{{MakeCamera(1)}, false};
  };
  const auto reboot = []() { return true; };
  const auto sleep = [](std::chrono::milliseconds) { return true; };
  const auto is_ok = [&]() { return ok; };
  const std::vector<DiscoveredCamera> result =
      SettleDevices({.enumerate_pass = enumerate,
                     .reboot_gmsl = reboot,
                     .sleep_while_ok = sleep,
                     .is_ok = is_ok},
                    kConfig);

  EXPECT_TRUE(result.empty());
  EXPECT_EQ(passes, 2);
}

TEST(CameraDiscoveryTest, SettleDevicesDropsTheFallbackWhenNoLongerOk) {
  // Shutdown begins during the wait after the first pass. The camera that
  // pass put into the fallback is not reported.
  bool ok = true;
  const auto enumerate = [](int) {
    return DiscoveryPass{{MakeCamera(1)}, false};
  };
  const auto reboot = []() { return true; };
  const auto sleep = [&](std::chrono::milliseconds) {
    ok = false;
    return true;
  };
  const auto is_ok = [&]() { return ok; };
  const std::vector<DiscoveredCamera> result =
      SettleDevices({.enumerate_pass = enumerate,
                     .reboot_gmsl = reboot,
                     .sleep_while_ok = sleep,
                     .is_ok = is_ok},
                    kConfig);

  EXPECT_TRUE(result.empty());
}

TEST(CameraDiscoveryTest, SettleDevicesStopsWhenSleepIsInterrupted) {
  int passes = 0;
  const auto enumerate = [&](int) {
    ++passes;
    return DiscoveryPass{{MakeCamera(1)}, false};
  };
  const auto reboot = []() { return true; };
  const auto sleep = [](std::chrono::milliseconds) { return false; };
  const auto is_ok = []() { return true; };
  const std::vector<DiscoveredCamera> result =
      SettleDevices({.enumerate_pass = enumerate,
                     .reboot_gmsl = reboot,
                     .sleep_while_ok = sleep,
                     .is_ok = is_ok},
                    kConfig);

  EXPECT_TRUE(result.empty());
  EXPECT_EQ(passes, 1);
}

TEST(CameraDiscoveryTest, SettleDevicesReportsNothingWhenStoppedDuringReset) {
  // Shutdown begins inside the reset callback, which reports that no reset
  // started, so the two cameras of the first pass stay in the fallback. The
  // wait that follows still completes. Only the check after the loop keeps
  // those cameras from being reported.
  bool ok = true;
  int passes = 0;
  int reboots = 0;
  const auto enumerate = [&](int) {
    ++passes;
    return DiscoveryPass{{MakeCamera(1), MakeCamera(2)}, true};
  };
  const auto reboot = [&]() {
    ++reboots;
    ok = false;
    return false;
  };
  const auto sleep = [](std::chrono::milliseconds) { return true; };
  const auto is_ok = [&]() { return ok; };
  const std::vector<DiscoveredCamera> result =
      SettleDevices({.enumerate_pass = enumerate,
                     .reboot_gmsl = reboot,
                     .sleep_while_ok = sleep,
                     .is_ok = is_ok},
                    kConfig);

  EXPECT_TRUE(result.empty());
  EXPECT_EQ(passes, 1);
  EXPECT_EQ(reboots, 1);
}

TEST(CameraDiscoveryTest, TopicHelpers) {
  const DiscoveredCamera stereo{.serial_number = 92232809,
                                .model = CameraModel::kZedXNano};
  const DiscoveredCamera mono{.serial_number = 301985430,
                              .model = CameraModel::kZedXOneGs};

  EXPECT_EQ(WrapperNamespace(stereo), "/zed/camera_92232809");
  EXPECT_EQ(WrapperNamespace(mono), "/zed/camera_301985430");
  EXPECT_EQ(ColorImageTopic(stereo),
            "/zed/camera_92232809/zed_node/left/color/raw/image");
  EXPECT_EQ(ColorImageTopic(mono),
            "/zed/camera_301985430/zed_node/rgb/color/raw/image");
  EXPECT_EQ(RightImageTopic(stereo),
            "/zed/camera_92232809/zed_node/right/color/raw/image");
  EXPECT_EQ(InfoTopic("/zed/camera_92232809/zed_node/left/color/raw/image"),
            "/zed/camera_92232809/zed_node/left/color/raw/camera_info");
  EXPECT_EQ(InfoTopic("image"), "camera_info");
}

}  // namespace
}  // namespace flowstate_zed
