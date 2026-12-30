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

#include "map_index.hpp"

#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace autoware::lidar_pose_initializer
{
MapIndex::MapIndex(const Points & points, const double column_size) : size_(column_size)
{
  if (points.empty()) throw std::invalid_argument("a map index needs points");
  low_ = points.front().head<2>();
  Eigen::Vector2d high = low_;
  for (const auto & point : points) {
    low_ = low_.cwiseMin(point.head<2>());
    high = high.cwiseMax(point.head<2>());
  }
  constexpr double max_columns = 1 << 25;  // large maps get larger columns
  while (((high - low_) / size_).prod() > max_columns) size_ *= 2.0;
  columns_x_ = column_x(high.x()) + 1;
  columns_y_ = column_y(high.y()) + 1;

  std::vector<uint32_t> column(points.size());
  begin_.assign(columns_x_ * columns_y_ + 1, 0);
  for (size_t i = 0; i < points.size(); ++i) {
    column[i] = column_x(points[i].x()) * columns_y_ + column_y(points[i].y());
    ++begin_[column[i] + 1];
  }
  std::partial_sum(begin_.begin(), begin_.end(), begin_.begin());
  std::vector<uint32_t> next(begin_.begin(), begin_.end() - 1);
  points_.resize(points.size());
  for (size_t i = 0; i < points.size(); ++i) points_[next[column[i]]++] = points[i];
  for (size_t i = 0; i + 1 < begin_.size(); ++i) {
    std::sort(
      points_.begin() + begin_[i], points_.begin() + begin_[i + 1],
      [](const auto & a, const auto & b) { return a.z() < b.z(); });
  }
}

void MapIndex::search_column(
  const int64_t column, const Eigen::Vector3d & position, Neighbour & best) const
{
  const auto first = points_.begin() + begin_[column];
  const auto last = points_.begin() + begin_[column + 1];
  const auto middle = std::lower_bound(
    first, last, position.z(), [](const auto & point, const double z) { return point.z() < z; });
  // Up and down from the height of the position, until the height alone is too far away
  const auto check = [&](const auto & point) {
    const double dz = point->z() - position.z();
    if (dz * dz > best.squared_distance) return false;
    const double squared_distance = (*point - position).squaredNorm();
    if (squared_distance < best.squared_distance)
      best = {point - points_.begin(), squared_distance};
    return true;
  };
  for (auto point = middle; point != last && check(point); ++point) {
  }
  for (auto point = middle; point != first && check(point - 1); --point) {
  }
}

Neighbour MapIndex::nearest(
  const Eigen::Vector3d & position, const double limit, const int64_t hint) const
{
  Neighbour best{-1, limit * limit};
  if (hint >= 0) {
    const double squared_distance = (points_[hint] - position).squaredNorm();
    if (squared_distance < best.squared_distance) best = {hint, squared_distance};
  }
  const int64_t own_x = column_x(position.x());
  const int64_t own_y = column_y(position.y());
  if (own_x >= 0 && own_x < columns_x_ && own_y >= 0 && own_y < columns_y_) {
    search_column(own_x * columns_y_ + own_y, position, best);
  }
  // Distance of the position from a column in one direction
  const auto gap = [this](const double low, const int64_t column, const double value) {
    const double start = low + static_cast<double>(column) * size_;
    return std::max({start - value, value - start - size_, 0.0});
  };
  const double reach = std::sqrt(best.squared_distance);
  for (int64_t x = first_x(position.x() - reach); x <= last_x(position.x() + reach); ++x) {
    const double gap_x = gap(low_.x(), x, position.x());
    if (gap_x * gap_x > best.squared_distance) continue;
    for (int64_t y = first_y(position.y() - reach); y <= last_y(position.y() + reach); ++y) {
      if (x == own_x && y == own_y) continue;
      const double gap_y = gap(low_.y(), y, position.y());
      if (gap_x * gap_x + gap_y * gap_y > best.squared_distance) continue;
      search_column(x * columns_y_ + y, position, best);
    }
  }
  return best;
}

std::vector<Neighbour> MapIndex::nearest(
  const Eigen::Vector3d & position, const double limit, const size_t count) const
{
  std::vector<Neighbour> found;
  for_each_near(position, limit, [&](const Eigen::Vector3d & point) {
    const double squared_distance = (point - position).squaredNorm();
    if (squared_distance < limit * limit)
      found.push_back({&point - points_.data(), squared_distance});
  });
  const size_t kept = std::min(count, found.size());
  std::partial_sort(
    found.begin(), found.begin() + kept, found.end(),
    [](const auto & a, const auto & b) { return a.squared_distance < b.squared_distance; });
  found.resize(kept);
  return found;
}
}  // namespace autoware::lidar_pose_initializer
