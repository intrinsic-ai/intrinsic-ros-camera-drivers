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

#ifndef FLOWSTATE_ZED_IMAGE_CONVERSION_H_
#define FLOWSTATE_ZED_IMAGE_CONVERSION_H_

#include <cstddef>
#include <cstdint>

#include "absl/status/statusor.h"
#include "absl/types/span.h"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace flowstate_zed {

// Borrowed view of raw BGR8 or BGRA8 pixels.
struct RawBgrImageView {
  absl::Span<const uint8_t> data;
  uint32_t width = 0;
  uint32_t height = 0;
  // Bytes from the start of one row to the start of the next.
  uint32_t step = 0;
  // 3 for BGR8, 4 for BGRA8.
  size_t channels = 0;
};

// Converts `src` into a tightly packed RGB8 image that carries `header`.
// Returns InvalidArgument if `src.channels` is neither 3 nor 4, if `src.step`
// is less than one row of pixels, or if `src.data` is shorter than
// `src.step * src.height` bytes (or null when non-empty).
absl::StatusOr<sensor_msgs::msg::Image> ConvertBgrToRgb8(
    const RawBgrImageView& src, const std_msgs::msg::Header& header);

}  // namespace flowstate_zed

#endif  // FLOWSTATE_ZED_IMAGE_CONVERSION_H_
