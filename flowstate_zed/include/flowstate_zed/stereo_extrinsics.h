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

#ifndef FLOWSTATE_ZED_STEREO_EXTRINSICS_H_
#define FLOWSTATE_ZED_STEREO_EXTRINSICS_H_

#include "absl/status/statusor.h"

namespace flowstate_zed {

// Plain 3D rigid transform (translation in meters, unit quaternion x, y, z, w).
struct RigidTransform {
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;
};

// Converts the ZED SDK's calibration_parameters_raw.stereo_transform (in
// COORDINATE_SYSTEM::IMAGE and UNIT::METER) into Flowstate's camera_t_sensor
// (left_t_right) convention.
//
// ZED SDK 5.5 stores R_{right<-left} together with
// [+|tx|, ty_{right<-left}, tz_{right<-left}] (positive baseline magnitude plus
// right<-left residual offsets). This reconstructs the consistent right_t_left
// transform with -|tx| (so the conversion remains valid even if a future SDK
// negates tx) and inverts it to left_t_right = (R^T, -R^T * t_{right<-left}).
//
// Returns InvalidArgument if any component is non-finite or the quaternion norm
// is near zero.
absl::StatusOr<RigidTransform> ZedRawStereoToCameraTSensor(
    const RigidTransform& raw_stereo_transform);

}  // namespace flowstate_zed

#endif  // FLOWSTATE_ZED_STEREO_EXTRINSICS_H_
