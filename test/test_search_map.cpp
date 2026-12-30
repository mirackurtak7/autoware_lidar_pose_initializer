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

#include "search_map.hpp"
#include "test_parameters.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <random>
#include <stdexcept>
#include <vector>

namespace autoware::lidar_pose_initializer
{
namespace
{
const MatchingParameters params = test_parameters();
const Ranges ranges{20.0, 25.0};
constexpr double radius = 3.0;
constexpr double inlier_distance = 0.1;
const Eigen::Vector3d origin(81000.0, 50000.0, 40.0);  // as large as MGRS coordinates

/// An asymmetric room, 3 m high. Random points, so that map and scan do not consist of the same.
Points sample_room(const int seed)
{
  const std::vector<Eigen::Vector2d> corners = {{-6, -4}, {7, -4}, {7, 5},
                                                {-2, 5},  {-2, 2}, {-6, 2}};
  std::mt19937 random(seed);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  Points points;
  for (int i = 0; i < 12000; ++i) {
    points.push_back(
      origin + Eigen::Vector3d(13 * uniform(random) - 6, 9 * uniform(random) - 4, 0));
  }
  for (size_t i = 0; i < corners.size(); ++i) {
    const Eigen::Vector2d wall = corners[(i + 1) % corners.size()] - corners[i];
    for (int j = 0; j < 300 * wall.norm(); ++j) {
      const Eigen::Vector2d place = corners[i] + uniform(random) * wall;
      points.push_back(origin + Eigen::Vector3d(place.x(), place.y(), 3 * uniform(random)));
    }
  }
  return points;
}

Points seen_from(const Pose & pose, const Points & points)
{
  Points scan;
  for (const auto & point : points) {
    scan.push_back(pose.rotation.transpose() * (point - pose.translation));
  }
  return scan;
}

Pose make_pose(const Eigen::Vector3d & offset, const double yaw)
{
  return {
    Eigen::AngleAxisd(radians(yaw), Eigen::Vector3d::UnitZ()).toRotationMatrix(), origin + offset};
}

std::vector<Match> search(const SearchMap & map, const Points & scan)
{
  return map.search(scan, ranges, inlier_distance, params.icp_starts_confirm);
}
}  // namespace

TEST(SearchMap, FindsPose)
{
  const SearchMap map(sample_room(0), {origin}, radius, ranges, params);
  for (const double yaw : {0.0, 100.0, -135.0}) {
    const Pose pose = make_pose({1.2, -0.7, 0.1}, yaw);
    const auto matches = search(map, seen_from(pose, sample_room(1)));
    ASSERT_EQ(matches.size(), 2U);
    EXPECT_GT(matches[0].overlap, 0.9);
    EXPECT_LT((matches[0].pose.translation - pose.translation).norm(), 0.05);
    EXPECT_LT(angle_between(matches[0].pose.yaw(), pose.yaw()), radians(0.5));
    EXPECT_LT(matches[1].overlap, matches[0].overlap - 0.2);
  }
}

TEST(SearchMap, FindsTheRightOneOfManyPlaces)
{
  Points points = sample_room(0);
  const size_t room = points.size();
  for (size_t i = 0; i < room; ++i) {  // a similar room elsewhere
    if (points[i].x() < origin.x() + 3.0) points.push_back(points[i] + Eigen::Vector3d(60, 0, 0));
  }
  const Points centers = {
    origin + Eigen::Vector3d(-60, 0, 0), origin, origin + Eigen::Vector3d(60, 0, 0),
    origin + Eigen::Vector3d(60, 60, 0)};
  const SearchMap map(points, centers, radius, ranges, params);
  EXPECT_GT(map.blocks().size(), 1U);
  const Pose pose = make_pose({1.2, -0.7, 0.0}, 0.0);
  const auto matches = search(map, seen_from(pose, sample_room(1)));
  EXPECT_LT((matches[0].pose.translation - pose.translation).norm(), 0.05);
  EXPECT_LT(matches[1].overlap, matches[0].overlap - 0.2);
}

TEST(SearchMap, UnknownPlaceHasLowOverlap)
{
  const SearchMap map(sample_room(0), {origin}, radius, ranges, params);
  std::mt19937 random(0);
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  Points scan;
  for (int i = 0; i < 3000; ++i) {
    scan.emplace_back(10 * uniform(random), 10 * uniform(random), 1.75 + 1.25 * uniform(random));
  }
  EXPECT_LT(search(map, scan)[0].overlap, 0.4);
}

TEST(SearchMap, NeedsMapAndStructure)
{
  const Points room = sample_room(0);
  EXPECT_THROW(
    SearchMap(room, {origin + Eigen::Vector3d(500, 0, 0)}, radius, ranges, params),
    std::invalid_argument);
  EXPECT_THROW(SearchMap(room, {}, radius, ranges, params), std::invalid_argument);
  const SearchMap map(room, {origin}, radius, ranges, params);
  EXPECT_THROW(search(map, {}), std::invalid_argument);
  EXPECT_THROW(search(map, Points(1000, Eigen::Vector3d::Zero())), std::invalid_argument);
}

TEST(SearchMap, CanBeStopped)
{
  const SearchMap map(sample_room(0), {origin}, radius, ranges, params);
  const auto stop = []() { throw std::runtime_error("stop"); };
  EXPECT_THROW(
    map.search(seen_from(make_pose({0, 0, 0}, 0), sample_room(1)), ranges, 0.1, 20, stop),
    std::runtime_error);
}

TEST(SearchMap, RaysPassThroughWallsOnlyAtWrongPlace)
{
  const SearchMap map(sample_room(0), {origin}, radius, ranges, params);
  Points room = seen_from(make_pose({0, 0, 0}, 0), sample_room(1));
  const auto rays = [&]() {
    return map.rays_through_map(Scan(room, ranges, Eigen::Matrix3d::Identity(), params), Pose());
  };
  EXPECT_LT(rays(), 0.02);
  for (auto & point : room) point.head<2>() *= 2.0;  // its walls are behind those of the map
  EXPECT_GT(rays(), 0.5);
}

TEST(SearchMap, PositionsLieOnTheGround)
{
  for (const double lane_height : {-1.0, 0.0, 1.0}) {
    const SearchMap map(
      sample_room(0), {origin + Eigen::Vector3d(0, 0, lane_height)}, radius, ranges, params);
    for (const auto & block : map.blocks()) {
      for (const auto & position : block) {
        const double height = position.point.z() + map.origin().z() - origin.z();
        EXPECT_NEAR(height, -params.search_depth, params.cell / 2);
      }
    }
  }
}

TEST(SearchMap, MeasuresPointSpacing)
{
  Points points;
  for (double x = 0.0; x < 20.0; x += 0.3) {
    for (double y = 0.0; y < 20.0; y += 0.3) points.emplace_back(x, y, 0.0);
  }
  EXPECT_NEAR(SearchMap(points, {{10, 10, 0}}, radius, ranges, params).spacing(), 0.3, 1e-6);
}
}  // namespace autoware::lidar_pose_initializer
