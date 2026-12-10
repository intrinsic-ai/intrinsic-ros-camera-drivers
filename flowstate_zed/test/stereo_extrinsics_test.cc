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

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "absl/status/status.h"
#include "absl/status/statusor.h"

namespace flowstate_zed {
namespace {

constexpr double kTol = 1e-12;

std::array<double, 3> TransformPoint(const RigidTransform& t,
                                     const std::array<double, 3>& p) {
  const double cx = 2.0 * (t.qy * p[2] - t.qz * p[1]);
  const double cy = 2.0 * (t.qz * p[0] - t.qx * p[2]);
  const double cz = 2.0 * (t.qx * p[1] - t.qy * p[0]);
  return {
      p[0] + t.qw * cx + (t.qy * cz - t.qz * cy) + t.tx,
      p[1] + t.qw * cy + (t.qz * cx - t.qx * cz) + t.ty,
      p[2] + t.qw * cz + (t.qx * cy - t.qy * cx) + t.tz,
  };
}

TEST(StereoExtrinsicsTest, PureBaselineIdentityPreservesPositiveXBaseline) {
  const absl::StatusOr<RigidTransform> out =
      ZedRawStereoToCameraTSensor({.tx = 0.018});

  ASSERT_TRUE(out.ok()) << out.status();
  EXPECT_NEAR(out->tx, 0.018, kTol);
  EXPECT_NEAR(out->ty, 0.0, kTol);
  EXPECT_NEAR(out->tz, 0.0, kTol);
  EXPECT_NEAR(out->qx, 0.0, kTol);
  EXPECT_NEAR(out->qy, 0.0, kTol);
  EXPECT_NEAR(out->qz, 0.0, kTol);
  EXPECT_NEAR(out->qw, 1.0, kTol);
}

TEST(StereoExtrinsicsTest, InvertsRightToLeftRotationAndNonBaselineOffsets) {
  // General 3-axis rotation (all quaternion components non-zero) with positive
  // baseline tx and non-zero right<-left ty, tz offsets so every Hamilton
  // cross-product term is exercised.
  const double raw_norm =
      std::hypot(std::hypot(0.3, -0.4), std::hypot(0.5, 0.7));
  const RigidTransform raw = {
      .tx = 0.020,
      .ty = 0.003,
      .tz = -0.005,
      .qx = 0.3 / raw_norm,
      .qy = -0.4 / raw_norm,
      .qz = 0.5 / raw_norm,
      .qw = 0.7 / raw_norm,
  };

  const absl::StatusOr<RigidTransform> l_t_r = ZedRawStereoToCameraTSensor(raw);
  ASSERT_TRUE(l_t_r.ok()) << l_t_r.status();

  // Verify exact SE(3) inverse property against consistent right_t_left.
  const RigidTransform r_t_l = {
      .tx = -0.020,
      .ty = 0.003,
      .tz = -0.005,
      .qx = raw.qx,
      .qy = raw.qy,
      .qz = raw.qz,
      .qw = raw.qw,
  };
  const std::array<double, 3> p_left = {0.15, -0.25, 0.80};
  const std::array<double, 3> p_right = TransformPoint(r_t_l, p_left);
  const std::array<double, 3> p_roundtrip = TransformPoint(*l_t_r, p_right);
  EXPECT_NEAR(p_roundtrip[0], p_left[0], kTol);
  EXPECT_NEAR(p_roundtrip[1], p_left[1], kTol);
  EXPECT_NEAR(p_roundtrip[2], p_left[2], kTol);
}

TEST(StereoExtrinsicsTest, NegativeRawTxMatchesPositiveRawTx) {
  // Guards against a future ZED SDK version negating tx in stereo_transform.
  const RigidTransform raw_pos = {
      .tx = 0.018002,
      .ty = -0.000065,
      .tz = 0.000325,
      .qx = -0.0005934,
      .qy = -0.0000567,
      .qz = -0.0001178,
      .qw = 0.9999998,
  };
  RigidTransform raw_neg = raw_pos;
  raw_neg.tx = -raw_pos.tx;

  const absl::StatusOr<RigidTransform> from_pos =
      ZedRawStereoToCameraTSensor(raw_pos);
  const absl::StatusOr<RigidTransform> from_neg =
      ZedRawStereoToCameraTSensor(raw_neg);

  ASSERT_TRUE(from_pos.ok()) << from_pos.status();
  ASSERT_TRUE(from_neg.ok()) << from_neg.status();
  EXPECT_NEAR(from_pos->tx, from_neg->tx, kTol);
  EXPECT_NEAR(from_pos->ty, from_neg->ty, kTol);
  EXPECT_NEAR(from_pos->tz, from_neg->tz, kTol);
  EXPECT_NEAR(from_pos->qx, from_neg->qx, kTol);
  EXPECT_NEAR(from_pos->qy, from_neg->qy, kTol);
  EXPECT_NEAR(from_pos->qz, from_neg->qz, kTol);
  EXPECT_NEAR(from_pos->qw, from_neg->qw, kTol);
}

TEST(StereoExtrinsicsTest, MatchesMeasuredZedXNanoFactoryCalibration) {
  // Factory calibration_parameters_raw.stereo_transform from ZED X Nano
  // (SN 92232809): R_{right<-left} with rotvec (-0.0680, -0.0065, -0.0135) deg
  // and t = (+18.002, -0.065, +0.325) mm.
  const double deg_to_rad = M_PI / 180.0;
  const double rx = -0.0680 * deg_to_rad;
  const double ry = -0.0065 * deg_to_rad;
  const double rz = -0.0135 * deg_to_rad;
  const double angle = std::sqrt(rx * rx + ry * ry + rz * rz);
  const double half = 0.5 * angle;
  const double k = std::sin(half) / angle;

  const absl::StatusOr<RigidTransform> l_t_r = ZedRawStereoToCameraTSensor({
      .tx = 0.018002,
      .ty = -0.000065,
      .tz = 0.000325,
      .qx = rx * k,
      .qy = ry * k,
      .qz = rz * k,
      .qw = std::cos(half),
  });

  ASSERT_TRUE(l_t_r.ok()) << l_t_r.status();
  // Positive baseline preserved; non-baseline offsets and rotation flipped.
  EXPECT_NEAR(l_t_r->tx, 0.018002, 1e-6);
  EXPECT_GT(l_t_r->ty, 0.0);
  EXPECT_LT(l_t_r->tz, 0.0);
  EXPECT_GT(l_t_r->qx, 0.0);
  EXPECT_GT(l_t_r->qy, 0.0);
  EXPECT_GT(l_t_r->qz, 0.0);
  EXPECT_GT(l_t_r->qw, 0.0);
}

TEST(StereoExtrinsicsTest, NormalizesNonUnitAndNegativeHemisphereQuaternion) {
  const double qx = -0.6;
  const double qy = 0.8;
  const double qz = -1.0;
  const double qw = -1.4;
  const double norm = std::hypot(std::hypot(qx, qy), std::hypot(qz, qw));
  const absl::StatusOr<RigidTransform> out = ZedRawStereoToCameraTSensor({
      .tx = 0.018,
      .ty = -0.002,
      .tz = 0.004,
      .qx = qx,
      .qy = qy,
      .qz = qz,
      .qw = qw,
  });

  ASSERT_TRUE(out.ok()) << out.status();
  // Conjugate with negative-hemisphere sign flip yields (-qx, -qy, -qz, qw)
  // negated -> (+qx/norm, +qy/norm, +qz/norm, -qw/norm) with qw > 0.
  EXPECT_NEAR(out->qx, qx / norm, kTol);
  EXPECT_NEAR(out->qy, qy / norm, kTol);
  EXPECT_NEAR(out->qz, qz / norm, kTol);
  EXPECT_NEAR(out->qw, -qw / norm, kTol);
  EXPECT_GT(out->qw, 0.0);

  const RigidTransform r_t_l = {
      .tx = -0.018,
      .ty = -0.002,
      .tz = 0.004,
      .qx = qx / norm,
      .qy = qy / norm,
      .qz = qz / norm,
      .qw = qw / norm,
  };
  const std::array<double, 3> p_left = {-0.10, 0.20, 0.65};
  const std::array<double, 3> p_roundtrip =
      TransformPoint(*out, TransformPoint(r_t_l, p_left));
  EXPECT_NEAR(p_roundtrip[0], p_left[0], kTol);
  EXPECT_NEAR(p_roundtrip[1], p_left[1], kTol);
  EXPECT_NEAR(p_roundtrip[2], p_left[2], kTol);
}

TEST(StereoExtrinsicsTest, RejectsNonFiniteAndNearZeroNormInputs) {
  const double kNan = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();

  for (const double bad : {kNan, kInf, -kInf}) {
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.tx = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.ty = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.tz = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.qx = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.qy = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.qz = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
    EXPECT_EQ(ZedRawStereoToCameraTSensor({.qw = bad}).status().code(),
              absl::StatusCode::kInvalidArgument);
  }
  EXPECT_EQ(ZedRawStereoToCameraTSensor({.qw = 0.0}).status().code(),
            absl::StatusCode::kInvalidArgument);
  EXPECT_EQ(ZedRawStereoToCameraTSensor({.qw = 1e-9}).status().code(),
            absl::StatusCode::kInvalidArgument);
  EXPECT_TRUE(ZedRawStereoToCameraTSensor({.qw = 1e-8}).ok());
}

}  // namespace
}  // namespace flowstate_zed
