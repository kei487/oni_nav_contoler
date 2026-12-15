#include <vector>

#include "gtest/gtest.h"
#include "oni_nav_controller/obstacle_model.hpp"

using oni_nav_controller::NmpcParams;
using oni_nav_controller::ObstacleModel;
using oni_nav_controller::Target2D;

TEST(ObstacleModelTest, ExcludesPointsNearTarget)
{
  ObstacleModel model;
  Target2D target;
  target.x = 2.0;
  target.y = 0.0;
  target.valid = true;

  std::vector<Eigen::Vector3d> points;
  points.emplace_back(2.1, 0.0, 0.5);
  points.emplace_back(1.0, 0.0, 0.5);

  const auto obstacles = model.build_obstacle_set(points, target);
  ASSERT_EQ(obstacles.size(), 1u);
  EXPECT_NEAR(obstacles.front().x(), 1.0, 1e-6);
}

TEST(ObstacleModelTest, KeepsOnlyPointsInHeightBandAndRangeRing)
{
  ObstacleModel model;
  std::vector<Eigen::Vector3d> points;
  points.emplace_back(1.0, 0.0, 0.0);   // floor
  points.emplace_back(1.0, 0.0, 2.0);   // above the robot
  points.emplace_back(0.1, 0.0, 0.5);   // inside footprint self-filter
  points.emplace_back(5.0, 0.0, 0.5);   // beyond obstacle_max_range
  points.emplace_back(1.5, 0.5, 0.5);

  const auto obstacles = model.build_obstacle_set(points, Target2D{});
  ASSERT_EQ(obstacles.size(), 1u);
  EXPECT_NEAR(obstacles.front().x(), 1.5, 1e-6);
  EXPECT_NEAR(obstacles.front().y(), 0.5, 1e-6);
}

TEST(ObstacleModelTest, KeepsNearFieldPointsOutsideFootprint)
{
  // Points between the footprint radius and the old 0.2 m cutoff must remain
  // available to the keep-out constraint.
  NmpcParams params;
  params.obstacle_min_range = 0.12;
  ObstacleModel model(params);
  std::vector<Eigen::Vector3d> points;
  points.emplace_back(0.08, 0.0, 0.5);  // body
  points.emplace_back(0.16, 0.0, 0.5);  // near-field obstacle

  const auto obstacles = model.build_obstacle_set(points, Target2D{});
  ASSERT_EQ(obstacles.size(), 1u);
  EXPECT_NEAR(obstacles.front().x(), 0.16, 1e-6);
}

TEST(ObstacleModelTest, ThinsPointsToOnePerGridCell)
{
  ObstacleModel model;
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 50; ++i) {
    points.emplace_back(1.01 + 0.001 * i, 0.01 + 0.001 * i, 0.5);
  }
  EXPECT_EQ(model.build_obstacle_set(points, Target2D{}).size(), 1u);
}

TEST(ObstacleModelTest, SelectsObstaclesClosestToPath)
{
  ObstacleModel model;
  std::vector<Eigen::Vector2d> path;
  for (int i = 0; i <= 20; ++i) {
    path.emplace_back(0.1 * i, 0.0);
  }
  std::vector<Eigen::Vector2d> obstacles;
  obstacles.emplace_back(1.0, 2.0);
  obstacles.emplace_back(1.0, 0.3);
  obstacles.emplace_back(0.0, -1.0);

  const auto selected = model.select_near_path(obstacles, path, 2);
  ASSERT_EQ(selected.size(), 2u);
  EXPECT_NEAR(selected[0].y(), 0.3, 1e-6);
  EXPECT_NEAR(selected[1].y(), -1.0, 1e-6);
}

TEST(ObstacleModelTest, KeepsSelectedWallPointsApart)
{
  NmpcParams params;
  params.d_safe = 0.4;
  ObstacleModel model(params);
  std::vector<Eigen::Vector2d> path;
  for (int i = 0; i <= 20; ++i) {
    path.emplace_back(0.1 * i, 0.0);
  }
  std::vector<Eigen::Vector2d> wall;
  for (int i = 0; i <= 20; ++i) {
    wall.emplace_back(0.1 * i, 0.3);
  }

  // 2 m of wall at 0.2 m spacing: about 11 points, never all 16 slots.
  const auto selected = model.select_near_path(wall, path, 16);
  EXPECT_GE(selected.size(), 8u);
  EXPECT_LE(selected.size(), 11u);
  for (size_t i = 0; i < selected.size(); ++i) {
    for (size_t j = i + 1; j < selected.size(); ++j) {
      EXPECT_GE((selected[i] - selected[j]).norm(), 0.2 - 1e-9);
    }
  }
}

TEST(ObstacleModelTest, MinDistanceFindsNearestPoint)
{
  ObstacleModel model;
  std::vector<Eigen::Vector2d> obstacles;
  obstacles.emplace_back(3.0, 0.0);
  obstacles.emplace_back(0.0, 4.0);

  const double dist = model.min_distance(0.0, 0.0, obstacles);
  EXPECT_NEAR(dist, 3.0, 1e-6);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
