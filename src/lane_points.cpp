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

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

namespace autoware::lidar_pose_initializer
{
Points lane_points(const lanelet::LaneletMap & map, const double spacing, const double level_height)
{
  Points kept;
  std::unordered_map<uint64_t, Points> kept_in_cell;
  const auto keep_if_new = [&](const Eigen::Vector3d & point) {
    const Eigen::Vector3i cell = to_cell({point.x(), point.y(), 0.0}, spacing);
    for (int x = -1; x <= 1; ++x) {
      for (int y = -1; y <= 1; ++y) {
        const auto near = kept_in_cell.find(cell_key(cell + Eigen::Vector3i(x, y, 0)));
        if (near == kept_in_cell.end()) continue;
        for (const auto & other : near->second) {
          const Eigen::Vector3d offset = point - other;
          if (offset.head<2>().norm() < spacing && std::abs(offset.z()) <= level_height) return;
        }
      }
    }
    kept_in_cell[cell_key(cell)].push_back(point);
    kept.push_back(point);
  };

  std::unordered_set<lanelet::Id> done;  // neighbouring lanelets share a bound
  for (const auto & lanelet : map.laneletLayer) {
    for (const auto & bound : {lanelet.leftBound(), lanelet.rightBound()}) {
      if (!done.insert(bound.id()).second) continue;
      for (size_t i = 0; i + 1 < bound.size(); ++i) {
        const Eigen::Vector3d start = bound[i].basicPoint();
        const Eigen::Vector3d way = bound[i + 1].basicPoint() - start;
        const int steps = std::max(1, static_cast<int>(std::ceil(way.norm() / (spacing / 4.0))));
        for (int j = 0; j <= steps; ++j) keep_if_new(start + way * j / steps);
      }
    }
  }
  return kept;
}
}  // namespace autoware::lidar_pose_initializer
