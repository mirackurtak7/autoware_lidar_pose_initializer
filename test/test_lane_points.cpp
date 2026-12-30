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

#include "lane_points.hpp"

#include <gtest/gtest.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/utility/Utilities.h>

namespace autoware::lidar_pose_initializer
{
namespace
{
lanelet::LineString3d make_line(const double y, const double z)
{
  using lanelet::Point3d;
  using lanelet::utils::getId;
  return lanelet::LineString3d(
    getId(), {Point3d(getId(), 0.0, y, z), Point3d(getId(), 100.0, y, z)});
}
}  // namespace

TEST(LanePoints, LieOnTheBoundsWithTheirSpacing)
{
  const lanelet::Lanelet lane(lanelet::utils::getId(), make_line(0.0, 0.0), make_line(10.0, 0.0));
  const auto points = lane_points(*lanelet::utils::createMap({lane}), 4.0, 2.0);
  EXPECT_NEAR(static_cast<double>(points.size()), 2 * 26, 2);
  for (size_t i = 0; i < points.size(); ++i) {
    EXPECT_TRUE(points[i].y() == 0.0 || points[i].y() == 10.0);
    for (size_t j = 0; j < i; ++j) EXPECT_GE((points[i] - points[j]).norm(), 4.0);
  }
}

TEST(LanePoints, KeepsLevelsApart)
{
  const auto count = [](const double height) {
    const lanelet::Lanelet low(lanelet::utils::getId(), make_line(0.0, 0.0), make_line(10.0, 0.0));
    const lanelet::Lanelet high(
      lanelet::utils::getId(), make_line(0.0, height), make_line(10.0, height));
    return lane_points(*lanelet::utils::createMap({low, high}), 4.0, 2.0).size();
  };
  EXPECT_EQ(count(5.0), 2 * count(0.0));
  EXPECT_EQ(count(1.0), count(0.0));
}

TEST(LanePoints, EmptyMap)
{
  EXPECT_TRUE(lane_points(lanelet::LaneletMap(), 4.0, 2.0).empty());
}
}  // namespace autoware::lidar_pose_initializer
