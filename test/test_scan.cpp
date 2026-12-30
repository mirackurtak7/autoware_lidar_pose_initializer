// Copyright 2026 The Autoware Contributors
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

#include "scan.hpp"
#include "test_parameters.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <vector>

namespace autoware::lidar_pose_initializer
{
namespace
{
const MatchingParameters params = test_parameters();

/// Random points in a box, on its floor if it has no height
void add_box(
  Points & points, const Eigen::Vector3d & low, const Eigen::Vector3d & high, const int count)
{
  static std::mt19937 random(0);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  for (int i = 0; i < count; ++i) {
    const Eigen::Vector3d share(uniform(random), uniform(random), uniform(random));
    points.push_back(low + share.cwiseProduct(high - low));
  }
}

double tilt_after_levelling(const double degrees)
{
  Points points;
  add_box(points, {-10.0, -10.0, 0.0}, {10.0, 10.0, 0.0}, 4000);
  add_box(points, {5.0, -10.0, 0.0}, {5.1, 10.0, 3.0}, 1000);
  const Eigen::Matrix3d tilt =
    Eigen::AngleAxisd(radians(degrees), Eigen::Vector3d(1.0, 1.0, 0.0).normalized())
      .toRotationMatrix();
  for (auto & point : points) point = tilt * point;
  return std::acos(std::min((levelling(points, params) * tilt)(2, 2), 1.0)) * 180.0 / M_PI;
}
}  // namespace

TEST(Scan, LevelsTiltedVehicle)
{
  EXPECT_LT(tilt_after_levelling(6.0), 0.5);
  EXPECT_NEAR(tilt_after_levelling(1.0), 1.0, 1e-6);    // left to the alignment
  EXPECT_NEAR(tilt_after_levelling(30.0), 30.0, 1e-6);  // no ground
}

TEST(Scan, GroundClearanceFollowsRisingRoad)
{
  Points points;
  for (double x = 0.0; x < 20.0; x += 0.25) {
    for (double y = 0.0; y < 5.0; y += 0.25) points.emplace_back(x, y, 0.05 * x);
  }
  points.emplace_back(10.0, 2.0, 2.5);
  const auto clearance = ground_clearance(points, params);
  EXPECT_LT(*std::max_element(clearance.begin(), clearance.end() - 1), params.floor_height);
  EXPECT_NEAR(clearance.back(), 2.0, 0.1);
}

TEST(Scan, FindsVehiclesButNotWallsAndTrees)
{
  Points points;
  add_box(points, {-20.0, -20.0, 0.0}, {20.0, 20.0, 0.0}, 20000);
  const size_t floor = points.size();
  add_box(points, {5.0, 3.0, 0.4}, {9.5, 4.8, 1.6}, 1000);  // car
  const size_t car = points.size();
  add_box(points, {-15.0, 8.0, 0.0}, {15.0, 8.2, 3.0}, 6000);   // wall
  add_box(points, {-5.0, -5.0, 0.0}, {-4.6, -4.6, 6.0}, 1000);  // trunk
  const auto found = find_road_users(points, ground_clearance(points, params), params);
  EXPECT_EQ(std::count(found.begin(), found.begin() + floor, true), 0);
  EXPECT_EQ(std::count(found.begin() + floor, found.begin() + car, true), 1000);
  EXPECT_EQ(std::count(found.begin() + car, found.end(), true), 0);
}

TEST(Scan, PanoramaGivesNearestPoint)
{
  const Panorama view({{10.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {0.0, -7.0, 0.0}});
  EXPECT_DOUBLE_EQ(view.distance({1.0, 0.0, 0.0}), 5.0);
  EXPECT_DOUBLE_EQ(view.distance({0.0, -1.0, 0.0}), 7.0);
  EXPECT_TRUE(std::isinf(view.distance({-1.0, 0.0, 0.0})));
}
}  // namespace autoware::lidar_pose_initializer
