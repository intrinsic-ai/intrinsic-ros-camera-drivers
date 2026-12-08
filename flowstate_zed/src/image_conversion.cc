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

#include <cstddef>
#include <cstdint>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/str_cat.h"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace flowstate_zed {
namespace {

using ::sensor_msgs::msg::Image;

// Writes one RGB8 row from `width` pixels of kChannels bytes each, B first.
// The channel count is a template parameter so that each instantiation has a
// constant stride, which the compiler needs to vectorize the loop.
template <size_t kChannels>
void ConvertRow(const uint8_t* __restrict__ src, uint8_t* __restrict__ dst,
                size_t width) {
  for (size_t x = 0; x < width; ++x) {
    dst[0] = src[2];
    dst[1] = src[1];
    dst[2] = src[0];
    src += kChannels;
    dst += 3;
  }
}

}  // namespace

absl::StatusOr<Image> ConvertBgrToRgb8(const RawBgrImageView& src,
                                       const std_msgs::msg::Header& header) {
  if (src.channels != 3 && src.channels != 4) {
    return absl::InvalidArgumentError(
        absl::StrCat("Unsupported channel count: ", src.channels));
  }
  const size_t width = src.width;
  const size_t height = src.height;
  const size_t src_step = src.step;
  if (src_step < width * src.channels) {
    return absl::InvalidArgumentError(
        absl::StrCat("Row step too small: ", src_step, " bytes for width ",
                     width, " with ", src.channels, " channels"));
  }
  const size_t required_bytes = src_step * height;
  if (src.data.size() < required_bytes) {
    return absl::InvalidArgumentError(
        absl::StrCat("Image buffer too small: ", src.data.size(), " bytes for ",
                     width, "x", height, " with step ", src_step));
  }
  if (required_bytes > 0 && src.data.data() == nullptr) {
    return absl::InvalidArgumentError("Image buffer pointer is null");
  }

  const size_t dst_step = 3 * width;
  Image dst;
  dst.header = header;
  dst.width = src.width;
  dst.height = src.height;
  dst.encoding = sensor_msgs::image_encodings::RGB8;
  dst.is_bigendian = false;
  // Fits: dst_step <= src_step, which came from a uint32_t.
  dst.step = static_cast<uint32_t>(dst_step);
  dst.data.resize(dst_step * height);

  for (size_t y = 0; y < height; ++y) {
    const uint8_t* src_row = src.data.data() + y * src_step;
    uint8_t* dst_row = dst.data.data() + y * dst_step;
    if (src.channels == 3) {
      ConvertRow<3>(src_row, dst_row, width);
    } else {
      ConvertRow<4>(src_row, dst_row, width);
    }
  }
  return dst;
}

}  // namespace flowstate_zed
