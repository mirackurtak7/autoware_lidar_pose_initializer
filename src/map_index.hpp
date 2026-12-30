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

#ifndef MAP_INDEX_HPP_
#define MAP_INDEX_HPP_

#include "types.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace autoware::lidar_pose_initializer
{
struct Neighbour
{
  int64_t index = -1;  // in MapIndex::points(), -1: none
  double squared_distance = 0.0;
};

/**
 * @brief Finds the points of a map near a position.
 *
 * The points are stored in square columns, sorted by height within each. In a map, which is wide
 * and low, and for the short distances of the ICP this is faster than a k-d tree.
 */
class MapIndex
{
public:
  MapIndex(const Points & points, double column_size);

  const Points & points() const { return points_; }

  /// The nearest point closer than limit. A hint is the index of a point that is probably near.
  Neighbour nearest(const Eigen::Vector3d & position, double limit, int64_t hint = -1) const;

  /// Up to count points closer than limit, nearest first
  std::vector<Neighbour> nearest(
    const Eigen::Vector3d & position, double limit, size_t count) const;

  /// Call use(point) for all points in the columns that touch the square of +-range
  template <class Use>
  void for_each_near(const Eigen::Vector3d & position, const double range, const Use & use) const
  {
    for (int64_t x = first_x(position.x() - range); x <= last_x(position.x() + range); ++x) {
      for (int64_t y = first_y(position.y() - range); y <= last_y(position.y() + range); ++y) {
        const int64_t column = x * columns_y_ + y;
        for (uint32_t i = begin_[column]; i < begin_[column + 1]; ++i) use(points_[i]);
      }
    }
  }

private:
  int64_t column_x(const double x) const { return std::floor((x - low_.x()) / size_); }
  int64_t column_y(const double y) const { return std::floor((y - low_.y()) / size_); }
  int64_t first_x(const double x) const { return std::max<int64_t>(column_x(x), 0); }
  int64_t first_y(const double y) const { return std::max<int64_t>(column_y(y), 0); }
  int64_t last_x(const double x) const { return std::min(column_x(x), columns_x_ - 1); }
  int64_t last_y(const double y) const { return std::min(column_y(y), columns_y_ - 1); }

  void search_column(int64_t column, const Eigen::Vector3d & position, Neighbour & best) const;

  double size_;
  Eigen::Vector2d low_;
  int64_t columns_x_;
  int64_t columns_y_;
  std::vector<uint32_t> begin_;  // of every column in points_
  Points points_;
};
}  // namespace autoware::lidar_pose_initializer

#endif  // MAP_INDEX_HPP_
