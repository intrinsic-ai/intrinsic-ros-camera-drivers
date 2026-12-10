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

#include "flowstate_zed/stereo_extrinsics.h"

#include <cmath>

#include "absl/status/status.h"
#include "absl/status/statusor.h"

namespace flowstate_zed {
namespace {

constexpr double kMinQuaternionNorm = 1e-9;

bool AllFinite(const RigidTransform& t) {
  return std::isfinite(t.tx) && std::isfinite(t.ty) && std::isfinite(t.tz) &&
         std::isfinite(t.qx) && std::isfinite(t.qy) && std::isfinite(t.qz) &&
         std::isfinite(t.qw);
}

}  // namespace

absl::StatusOr<RigidTransform> ZedRawStereoToCameraTSensor(
    const RigidTransform& raw_stereo_transform) {
  if (!AllFinite(raw_stereo_transform)) {
    return absl::InvalidArgumentError(
        "Raw stereo transform contains non-finite component(s)");
  }

  const double norm =
      std::hypot(std::hypot(raw_stereo_transform.qx, raw_stereo_transform.qy),
                 std::hypot(raw_stereo_transform.qz, raw_stereo_transform.qw));
  if (!(norm > kMinQuaternionNorm)) {
    return absl::InvalidArgumentError(
        "Raw stereo transform quaternion has near-zero norm");
  }

  // Unit quaternion representing R = R_{right<-left}.
  const double qx = raw_stereo_transform.qx / norm;
  const double qy = raw_stereo_transform.qy / norm;
  const double qz = raw_stereo_transform.qz / norm;
  const double qw = raw_stereo_transform.qw / norm;

  // Consistent right_t_left translation in COORDINATE_SYSTEM::IMAGE (right
  // optical center is at +baseline along left +X, so left origin is at -|tx|
  // along right X).
  const double t_rl_x = -std::abs(raw_stereo_transform.tx);
  const double t_rl_y = raw_stereo_transform.ty;
  const double t_rl_z = raw_stereo_transform.tz;

  // Inverse rotation R_inv = R^T with canonical non-negative scalar part.
  const double sign = (qw < 0.0) ? -1.0 : 1.0;
  const double inv_qx = -qx * sign;
  const double inv_qy = -qy * sign;
  const double inv_qz = -qz * sign;
  const double inv_qw = qw * sign;

  // t_lr = -R^T * t_rl = rotate(q_inv, -t_rl).
  const double vx = -t_rl_x;
  const double vy = -t_rl_y;
  const double vz = -t_rl_z;

  // Hamilton product rotation: v' = v + w * c + cross(u, c), c = 2 * cross(u,
  // v).
  const double cx = 2.0 * (inv_qy * vz - inv_qz * vy);
  const double cy = 2.0 * (inv_qz * vx - inv_qx * vz);
  const double cz = 2.0 * (inv_qx * vy - inv_qy * vx);

  const double t_lr_x = vx + inv_qw * cx + (inv_qy * cz - inv_qz * cy);
  const double t_lr_y = vy + inv_qw * cy + (inv_qz * cx - inv_qx * cz);
  const double t_lr_z = vz + inv_qw * cz + (inv_qx * cy - inv_qy * cx);

  return RigidTransform{
      .tx = t_lr_x,
      .ty = t_lr_y,
      .tz = t_lr_z,
      .qx = inv_qx,
      .qy = inv_qy,
      .qz = inv_qz,
      .qw = inv_qw,
  };
}

}  // namespace flowstate_zed
