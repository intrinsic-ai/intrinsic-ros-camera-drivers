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

#include "flowstate_zed/image_conversion.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/types/span.h"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace flowstate_zed {
namespace {

using ::sensor_msgs::msg::Image;
using ::std_msgs::msg::Header;

Header TestHeader() {
  Header header;
  header.frame_id = "zed_left_optical";
  header.stamp.sec = 42;
  header.stamp.nanosec = 123456;
  return header;
}

absl::StatusCode ConvertCode(const RawBgrImageView& src) {
  return ConvertBgrToRgb8(src, TestHeader()).status().code();
}

// An asymmetric 3x2 view over `data` so width/height swaps fail.
RawBgrImageView ThreeByTwo(absl::Span<const uint8_t> data, uint32_t step,
                           size_t channels) {
  return {.data = data,
          .width = 3,
          .height = 2,
          .step = step,
          .channels = channels};
}

TEST(ImageConversionTest, ConvertsPackedBgr8ToRgb8) {
  const std::vector<uint8_t> src = {
      10,  20,  30,  40,  50,  60,  70,  80,  90,
      100, 110, 120, 130, 140, 150, 160, 170, 180,
  };

  const absl::StatusOr<Image> image = ConvertBgrToRgb8(
      ThreeByTwo(src, /*step=*/9, /*channels=*/3), TestHeader());

  ASSERT_TRUE(image.ok()) << image.status();
  EXPECT_EQ(image->header.frame_id, "zed_left_optical");
  EXPECT_EQ(image->header.stamp.sec, 42);
  EXPECT_EQ(image->header.stamp.nanosec, 123456u);
  EXPECT_EQ(image->width, 3u);
  EXPECT_EQ(image->height, 2u);
  EXPECT_EQ(image->step, 9u);
  EXPECT_EQ(image->encoding, sensor_msgs::image_encodings::RGB8);
  EXPECT_EQ(image->is_bigendian, 0u);
  EXPECT_EQ(image->data,
            (std::vector<uint8_t>{30, 20, 10, 60, 50, 40, 90, 80, 70, 120, 110,
                                  100, 150, 140, 130, 180, 170, 160}));
}

TEST(ImageConversionTest, RepacksPaddedBgr8ToTightRgb8) {
  // 3x2 BGR8 with 2 bytes of padding after each row.
  const std::vector<uint8_t> src = {
      1,  2,  3,  4,  5,  6,  7,  8,  9,  0xAA, 0xBB,
      10, 11, 12, 13, 14, 15, 16, 17, 18, 0xCC, 0xDD,
  };

  const absl::StatusOr<Image> image = ConvertBgrToRgb8(
      ThreeByTwo(src, /*step=*/11, /*channels=*/3), TestHeader());

  ASSERT_TRUE(image.ok()) << image.status();
  EXPECT_EQ(image->width, 3u);
  EXPECT_EQ(image->height, 2u);
  EXPECT_EQ(image->step, 9u);
  EXPECT_EQ(image->data,
            (std::vector<uint8_t>{3, 2, 1, 6, 5, 4, 9, 8, 7, 12, 11, 10, 15, 14,
                                  13, 18, 17, 16}));
}

TEST(ImageConversionTest, ConvertsPaddedBgra8ToTightRgb8) {
  // 3x2 BGRA8 with 4 bytes of padding after each row.
  const std::vector<uint8_t> src = {
      11, 22, 33, 255, 44, 55, 66, 128, 77, 88, 99, 64, 0, 0, 0, 0,
      1,  2,  3,  255, 4,  5,  6,  128, 7,  8,  9,  64, 0, 0, 0, 0,
  };

  const absl::StatusOr<Image> image = ConvertBgrToRgb8(
      ThreeByTwo(src, /*step=*/16, /*channels=*/4), TestHeader());

  ASSERT_TRUE(image.ok()) << image.status();
  EXPECT_EQ(image->width, 3u);
  EXPECT_EQ(image->height, 2u);
  EXPECT_EQ(image->step, 9u);
  EXPECT_EQ(image->data, (std::vector<uint8_t>{33, 22, 11, 66, 55, 44, 99, 88,
                                               77, 3, 2, 1, 6, 5, 4, 9, 8, 7}));
}

TEST(ImageConversionTest, ConvertsAnEmptyImage) {
  const absl::StatusOr<Image> image =
      ConvertBgrToRgb8({.channels = 3}, TestHeader());

  ASSERT_TRUE(image.ok()) << image.status();
  EXPECT_EQ(image->header.frame_id, "zed_left_optical");
  EXPECT_EQ(image->encoding, sensor_msgs::image_encodings::RGB8);
  EXPECT_EQ(image->width, 0u);
  EXPECT_EQ(image->height, 0u);
  EXPECT_TRUE(image->data.empty());
}

TEST(ImageConversionTest, RejectsUnsupportedChannelCounts) {
  const std::vector<uint8_t> src(64, 0);

  EXPECT_EQ(ConvertCode(ThreeByTwo(src, /*step=*/12, /*channels=*/1)),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(ConvertCode(ThreeByTwo(src, /*step=*/15, /*channels=*/5)),
            absl::StatusCode::kInvalidArgument);
}

TEST(ImageConversionTest, RejectsAStepShorterThanOneRow) {
  const std::vector<uint8_t> src(64, 0);

  // One byte short of a row of three BGR8 pixels.
  EXPECT_EQ(ConvertCode(ThreeByTwo(src, /*step=*/8, /*channels=*/3)),
            absl::StatusCode::kInvalidArgument);
  // Long enough for three BGR8 pixels, one byte short of three BGRA8 pixels.
  EXPECT_EQ(ConvertCode(ThreeByTwo(src, /*step=*/11, /*channels=*/4)),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(ConvertCode(ThreeByTwo(src, /*step=*/12, /*channels=*/4)),
            absl::StatusCode::kOk);
}

TEST(ImageConversionTest, RejectsABufferShorterThanStepTimesHeight) {
  const std::vector<uint8_t> src(64, 0);
  const absl::Span<const uint8_t> bytes = src;

  // One byte short without padding.
  EXPECT_EQ(
      ConvertCode(ThreeByTwo(bytes.first(17), /*step=*/9, /*channels=*/3)),
      absl::StatusCode::kInvalidArgument);
  // Enough bytes for the pixels, one short once the row padding is counted.
  EXPECT_EQ(
      ConvertCode(ThreeByTwo(bytes.first(21), /*step=*/11, /*channels=*/3)),
      absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(
      ConvertCode(ThreeByTwo(bytes.first(22), /*step=*/11, /*channels=*/3)),
      absl::StatusCode::kOk);
}

TEST(ImageConversionTest, RejectsANullBuffer) {
  const absl::Span<const uint8_t> null_bytes(nullptr, 18);

  EXPECT_EQ(ConvertCode(ThreeByTwo(null_bytes, /*step=*/9, /*channels=*/3)),
            absl::StatusCode::kInvalidArgument);
}

}  // namespace
}  // namespace flowstate_zed
