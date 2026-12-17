#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"
#include "oni_nav_controller/lidar_point_filter.hpp"

namespace oni_nav_controller
{

TEST(LidarPointFilter, RejectsNoReturnBeforeApplyingSensorOffset)
{
  const LidarSelfFilter filter;
  Eigen::Isometry3d source_to_base = Eigen::Isometry3d::Identity();
  source_to_base.translation() = Eigen::Vector3d(0.3, 0.0, 0.2);

  EXPECT_FALSE(filter.point_in_base(Eigen::Vector3d::Zero(), source_to_base));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(filter.point_in_base(Eigen::Vector3d(0.1, nan, 0.0), source_to_base));

  // A real return that happens to transform to the base origin is still valid here.
  const auto point = filter.point_in_base(-source_to_base.translation(), source_to_base);
  ASSERT_TRUE(point);
  EXPECT_TRUE(point->isZero(0.0));
}

TEST(LidarPointFilter, RemovesOnlyReturnsWithinTheBaseFrameCylinder)
{
  const LidarSelfFilter filter{0.35, 0.0, 0.55};
  Eigen::Isometry3d source_to_base = Eigen::Isometry3d::Identity();
  source_to_base.translation() = Eigen::Vector3d(0.3, 0.0, 0.2);

  // Outside the mask in sensor coordinates, inside it once transformed.
  EXPECT_FALSE(filter.point_in_base(Eigen::Vector3d(-0.5, 0.0, 0.1), source_to_base));
  const auto obstacle = filter.point_in_base(Eigen::Vector3d(0.06, 0.0, 0.1), source_to_base);
  ASSERT_TRUE(obstacle);
  EXPECT_TRUE(obstacle->isApprox(Eigen::Vector3d(0.36, 0.0, 0.3)));
  EXPECT_TRUE(filter.point_in_base(Eigen::Vector3d(-0.1, 0.0, -0.21), source_to_base));
  EXPECT_TRUE(filter.point_in_base(Eigen::Vector3d(-0.1, 0.0, 0.36), source_to_base));
}

TEST(LidarPointFilter, PrismsUseTheirFourCornersAndBaseHeight)
{
  LidarSelfFilter filter;
  filter.prisms = LidarSelfFilter::parse_prisms({
    0.0, 0.0, 2.0, 0.0, 0.75, 0.75, 0.0, 2.0, 0.75,
    -2.0, 0.0, -3.0, 1.0, -2.0, 2.0, -1.0, 1.0, 0.5,
  });

  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(0.25, 0.25, 0.5)));
  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(0.5, 0.0, 0.0)));
  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(0.75, 0.75, 0.75)));
  EXPECT_FALSE(filter.excludes(Eigen::Vector3d(1.25, 1.25, 0.5)));
  EXPECT_FALSE(filter.excludes(Eigen::Vector3d(0.25, 0.25, -0.01)));
  EXPECT_FALSE(filter.excludes(Eigen::Vector3d(0.25, 0.25, 0.76)));
  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(-2.0, 1.0, 0.5)));
  EXPECT_FALSE(filter.excludes(Eigen::Vector3d(-2.9, 0.1, 0.5)));
}

TEST(LidarPointFilter, UsesEitherOrderOfBoxCornersAndCombinesShapes)
{
  LidarSelfFilter filter{0.35, 0.0, 0.55};
  filter.boxes = LidarSelfFilter::parse_boxes({
    0.0, -0.25, 1.0, -0.5, -0.5, 0.5,
    -0.5, 0.25, 0.5, 0.0, 0.5, 1.0,
  });
  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(0.0, 0.0, 0.25)));
  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(0.0, -0.5, 1.0)));
  EXPECT_TRUE(filter.excludes(Eigen::Vector3d(-0.25, 0.375, 0.75)));
  EXPECT_FALSE(filter.excludes(Eigen::Vector3d(0.001, -0.5, 1.0)));
  EXPECT_FALSE(filter.excludes(Eigen::Vector3d(-0.25, 0.0, 0.75)));
}

TEST(LidarPointFilter, RejectsMalformedOrDegenerateVolumes)
{
  EXPECT_TRUE(LidarSelfFilter::parse_prisms({}).empty());
  EXPECT_TRUE(LidarSelfFilter::parse_boxes({}).empty());
  EXPECT_THROW(LidarSelfFilter::parse_prisms({0.0}), std::invalid_argument);
  EXPECT_THROW(LidarSelfFilter::parse_boxes({0.0}), std::invalid_argument);
  EXPECT_THROW(
    LidarSelfFilter::parse_prisms({0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0}),
    std::invalid_argument);
  EXPECT_THROW(
    LidarSelfFilter::parse_prisms({0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0}),
    std::invalid_argument);
  EXPECT_THROW(
    LidarSelfFilter::parse_boxes({0.0, 0.0, 0.0, 0.0, 1.0, 1.0}), std::invalid_argument);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(
    LidarSelfFilter::parse_boxes({0.0, 0.0, 0.0, 1.0, nan, 1.0}), std::invalid_argument);
}

}  // namespace oni_nav_controller
