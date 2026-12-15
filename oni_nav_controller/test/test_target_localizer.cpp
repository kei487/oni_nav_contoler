#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "oni_nav_controller/target_localizer.hpp"

using oni_nav_controller::BBoxInput;
using oni_nav_controller::CameraTransform;
using oni_nav_controller::FailsafeParams;
using oni_nav_controller::TargetLocalizer;
using oni_nav_controller::TargetLocalizerParams;
using oni_nav_controller::TargetPhase;

namespace
{

TargetLocalizerParams default_params()
{
  TargetLocalizerParams params;
  params.h_thresh = 100.0;
  params.h_hysteresis = 10.0;
  params.K_calib = 200.0;
  params.image_width = 640.0;
  params.image_height = 480.0;
  params.lidar_stable_frames = 1;
  params.dbscan_eps = 0.3;
  params.dbscan_min_pts = 3;
  params.leg_cluster_min_height = 0.01;
  return params;
}

}  // namespace

TEST(TargetLocalizerTest, PhaseAComputesTargetFromBBox)
{
  TargetLocalizer localizer(default_params());

  BBoxInput bbox;
  bbox.u = 320.0;
  bbox.h = 50.0;
  bbox.area_ratio = 0.1;
  bbox.lost = false;

  CameraTransform tf;
  tf.valid = false;
  localizer.update(bbox, {}, tf, 0.05);

  const auto target = localizer.get_target();
  EXPECT_TRUE(target.valid);
  EXPECT_NEAR(target.x, 4.0, 0.1);
  EXPECT_NEAR(target.y, 0.0, 0.1);
  EXPECT_EQ(localizer.get_phase(), TargetPhase::A);
}

TEST(TargetLocalizerTest, PhaseBUsesLidarCluster)
{
  TargetLocalizerParams params = default_params();
  params.h_thresh = 50.0;
  TargetLocalizer localizer(params);

  BBoxInput bbox;
  bbox.u = 320.0;
  bbox.h = 120.0;
  bbox.area_ratio = 0.2;
  bbox.lost = false;

  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 8; ++i) {
    points.emplace_back(2.0 + 0.02 * i, 0.05 * i, 0.1);
  }

  CameraTransform tf;
  tf.valid = true;
  Eigen::Matrix3d rotation;
  rotation << 0.0, -1.0, 0.0,
    0.0, 0.0, -1.0,
    1.0, 0.0, 0.0;
  tf.base_to_camera.linear() = rotation;
  localizer.update(bbox, points, tf, 0.05);

  const auto target = localizer.get_target();
  EXPECT_TRUE(target.valid);
  EXPECT_NEAR(target.x, 2.0, 0.5);
  EXPECT_NEAR(target.y, 0.0, 0.5);
}

TEST(TargetLocalizerTest, TargetLostTriggersStop)
{
  FailsafeParams failsafe_params;
  failsafe_params.target_lost_timeout_ms = 100.0;
  TargetLocalizer localizer(default_params(), failsafe_params);

  BBoxInput bbox;
  bbox.lost = true;
  CameraTransform tf;

  for (int i = 0; i < 7; ++i) {
    localizer.update(bbox, {}, tf, 0.05);
  }

  EXPECT_TRUE(localizer.should_stop());
  EXPECT_FALSE(localizer.is_target_valid());
}

TEST(TargetLocalizerTest, BboxToBearingCenterIsZero)
{
  const double bearing = TargetLocalizer::bbox_to_bearing(320.0, 640.0, 1.047);
  EXPECT_NEAR(bearing, 0.0, 1e-3);
}

TEST(TargetLocalizerTest, PhaseATargetOnImageRightIsOnRobotRight)
{
  TargetLocalizer localizer(default_params());

  BBoxInput bbox;
  bbox.u = 480.0;
  bbox.h = 50.0;
  bbox.area_ratio = 0.1;
  bbox.lost = false;

  CameraTransform tf;
  tf.valid = false;
  localizer.update(bbox, {}, tf, 0.05);

  const auto target = localizer.get_target();
  EXPECT_TRUE(target.valid);
  EXPECT_GT(target.x, 0.0);
  EXPECT_LT(target.y, 0.0);
  EXPECT_GT(TargetLocalizer::bbox_to_bearing(160.0, 640.0, 1.047), 0.0);
}

TEST(TargetLocalizerTest, PhaseBFallsBackWhenClusterBearingDisagrees)
{
  TargetLocalizerParams params = default_params();
  params.h_thresh = 50.0;
  params.phase_b_max_bearing_error = 15.0 * M_PI / 180.0;
  TargetLocalizer localizer(params);

  // BBox says the target is on the image center (bearing ~0).
  BBoxInput bbox;
  bbox.u = 320.0;
  bbox.h = 120.0;
  bbox.area_ratio = 0.2;
  bbox.lost = false;

  // LiDAR cluster is far to the left (~45 deg), so Phase B must be rejected.
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 8; ++i) {
    points.emplace_back(1.5 + 0.02 * i, 1.5 + 0.02 * i, 0.05 + 0.02 * i);
  }

  CameraTransform tf;
  tf.valid = true;
  Eigen::Matrix3d rotation;
  rotation << 0.0, -1.0, 0.0,
    0.0, 0.0, -1.0,
    1.0, 0.0, 0.0;
  tf.base_to_camera.linear() = rotation;
  localizer.update(bbox, points, tf, 0.05);

  const auto target = localizer.get_target();
  ASSERT_TRUE(target.valid);
  EXPECT_NEAR(target.y, 0.0, 0.15);
  EXPECT_LT(std::abs(std::atan2(target.y, target.x)), 10.0 * M_PI / 180.0);
}

TEST(TargetLocalizerTest, PhaseAAndPhaseBAgreeOnLateralSide)
{
  TargetLocalizerParams params = default_params();
  params.h_thresh = 50.0;

  // Cluster about 0.6 m to the robot's left at 2 m; the camera sees it left of center.
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 8; ++i) {
    points.emplace_back(2.0 + 0.02 * i, 0.55 + 0.02 * i, 0.05 + 0.02 * i);
  }

  BBoxInput bbox;
  bbox.u = 220.0;
  bbox.h = 120.0;
  bbox.area_ratio = 0.2;
  bbox.lost = false;

  CameraTransform no_tf;
  no_tf.valid = false;
  TargetLocalizer phase_a_localizer(params);
  phase_a_localizer.update(bbox, {}, no_tf, 0.05);

  CameraTransform tf;
  tf.valid = true;
  Eigen::Matrix3d rotation;
  rotation << 0.0, -1.0, 0.0,
    0.0, 0.0, -1.0,
    1.0, 0.0, 0.0;
  tf.base_to_camera.linear() = rotation;
  TargetLocalizer phase_b_localizer(params);
  phase_b_localizer.update(bbox, points, tf, 0.05);

  const auto phase_a = phase_a_localizer.get_target();
  const auto phase_b = phase_b_localizer.get_target();
  ASSERT_TRUE(phase_a.valid);
  ASSERT_TRUE(phase_b.valid);
  EXPECT_EQ(phase_a_localizer.get_phase(), TargetPhase::A);
  EXPECT_EQ(phase_b_localizer.get_phase(), TargetPhase::B);
  EXPECT_GT(phase_a.y, 0.0);
  EXPECT_GT(phase_b.y, 0.0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
