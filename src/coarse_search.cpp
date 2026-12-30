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

#include "coarse_search.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <map>
#include <numeric>
#include <tuple>
#include <utility>
#include <vector>

namespace autoware::lidar_pose_initializer
{
namespace
{
/// Positions with the same height within their cell and the same slope read the same cells around
/// them. The height within the cell matters, and so does the slope: 1 deg moves a wall at 25 m by a
/// cell.
struct Kind
{
  float rise;     // [cells]
  float slope_x;  // [-]
  float slope_y;
  size_t begin;  // of its positions
  size_t end;
};

/// The coarse search of one block. The positions are sorted by kind.
class BlockSearch
{
public:
  BlockSearch(
    const std::vector<Position> & positions, const Likelihood & likelihood, const TurnedScan & scan,
    const bool tilted, const double coarse_range, const MatchingParameters & params)
  : grid_(likelihood.values.data()),
    level_(likelihood.strides.z()),
    limit_(static_cast<float>(std::floor(coarse_range / params.cell))),
    points_(scan.points),
    headings_(scan.yaws.size()),
    turned_(scan.turned)
  {
    using Key = std::tuple<int, int, int>;  // height step, slope in x and y
    std::map<Key, std::vector<std::pair<int32_t, uint32_t>>> kinds;  // grid index and position
    for (size_t i = 0; i < positions.size(); ++i) {
      const auto & [point, slope] = positions[i];
      const Eigen::Vector3i cell = to_cell(point, params.cell);
      const double within = point.z() / params.cell - cell.z();
      const int step =
        std::clamp(static_cast<int>(within * params.height_steps), 0, params.height_steps - 1);
      const auto slope_steps = [&](const double value) {
        return tilted ? static_cast<int>(std::lround(value / params.slope_step)) : 0;
      };
      kinds[{step, slope_steps(slope.x()), slope_steps(slope.y())}].emplace_back(
        likelihood.index(cell), i);
    }
    for (auto & [key, members] : kinds) {
      const auto & [step, x, y] = key;
      std::sort(members.begin(), members.end());
      const size_t begin = place_.size();
      for (const auto & [place, number] : members) {
        place_.push_back(place);
        number_.push_back(number);
        kind_of_.push_back(kinds_.size());
      }
      kinds_.push_back(
        {static_cast<float>((step + 0.5) / params.height_steps),
         static_cast<float>(x * params.slope_step), static_cast<float>(y * params.slope_step),
         begin, place_.size()});
    }
    flat_.reserve(turned_.size());
    for (const auto & point : turned_) {
      flat_.push_back(
        static_cast<int32_t>(std::floor(point.x() + 0.5F)) * likelihood.strides.x() +
        static_cast<int32_t>(std::floor(point.y() + 0.5F)) * likelihood.strides.y());
    }
  }

  /// The best (value, number of the position) per heading
  std::vector<std::vector<std::pair<double, uint32_t>>> run(const MatchingParameters & params)
  {
    const auto [few, few_average] =
      rate_with_few_points(std::min<size_t>(params.screening_points, points_));
    const std::vector<double> average = average_of_all_headings();

    std::vector<std::vector<std::pair<double, uint32_t>>> result(headings_);
    std::vector<double> value(place_.size());
    for (size_t heading = 0; heading < headings_; ++heading) {
      const float * row = &few[heading * place_.size()];
      for (size_t i = 0; i < value.size(); ++i) {
        value[i] = (row[i] - few_average[i]) / std::max(1.0F - few_average[i], 1e-3F);
      }
      std::vector<uint32_t> best(place_.size());
      std::iota(best.begin(), best.end(), 0);
      keep_largest(best, value, params.screened_positions);
      rate(heading, std::min<size_t>(params.middle_points, points_), average, best, value);
      keep_largest(best, value, params.middle_positions);
      rate(heading, points_, average, best, value);
      keep_largest(best, value, params.kept_positions);
      for (const auto i : best) result[heading].emplace_back(value[i], number_[i]);
    }
    return result;
  }

private:
  static void keep_largest(
    std::vector<uint32_t> & best, const std::vector<double> & value, const size_t count)
  {
    if (count >= best.size()) return;
    std::nth_element(
      best.begin(), best.begin() + count, best.end(),
      [&](const uint32_t a, const uint32_t b) { return value[a] > value[b]; });
    best.resize(count);
  }

  /// Grid indices of scan points relative to a position of this kind
  void find_cells(
    const Kind & kind, const Eigen::Vector3f * points, const int32_t * flat, const size_t count,
    std::vector<int32_t> & cells) const
  {
    cells.resize(count);
    for (size_t i = 0; i < count; ++i) {
      const auto & point = points[i];
      const float z = std::clamp(
        point.z() + kind.rise + kind.slope_x * point.x() + kind.slope_y * point.y(), -limit_,
        limit_ + 0.5F);
      auto cell = static_cast<int32_t>(z);
      cell -= static_cast<float>(cell) > z;  // floor, but the compiler can vectorize it
      cells[i] = flat[i] + cell * level_;
    }
  }

  /// sum[i] += grid[places[i] + cell] for all cells. Eight cells at a time are much faster.
  void add_cells(
    const std::vector<int32_t> & cells, const int32_t * places, const size_t count,
    uint32_t * sum) const
  {
    size_t j = 0;
    for (; j + 8 <= cells.size(); j += 8) {
      const uint8_t * a = grid_ + cells[j];
      const uint8_t * b = grid_ + cells[j + 1];
      const uint8_t * c = grid_ + cells[j + 2];
      const uint8_t * d = grid_ + cells[j + 3];
      const uint8_t * e = grid_ + cells[j + 4];
      const uint8_t * f = grid_ + cells[j + 5];
      const uint8_t * g = grid_ + cells[j + 6];
      const uint8_t * h = grid_ + cells[j + 7];
      for (size_t i = 0; i < count; ++i) {
        const int64_t p = places[i];
        sum[i] += a[p] + b[p] + c[p] + d[p] + e[p] + f[p] + g[p] + h[p];
      }
    }
    for (; j < cells.size(); ++j) {
      for (size_t i = 0; i < count; ++i) sum[i] += grid_[places[i] + cells[j]];
    }
  }

  /// Sum of the likelihood of some scan points at all positions
  void add_at_all_positions(
    const Eigen::Vector3f * points, const int32_t * flat, const size_t count,
    std::vector<uint32_t> & sum) const
  {
    sum.assign(place_.size(), 0);
    std::vector<int32_t> cells;
    for (const auto & kind : kinds_) {
      find_cells(kind, points, flat, count, cells);
      add_cells(cells, &place_[kind.begin], kind.end - kind.begin, &sum[kind.begin]);
    }
  }

  /// Fit of the first points for [heading * positions + position], and its average per position
  std::pair<std::vector<float>, std::vector<float>> rate_with_few_points(const size_t count) const
  {
    const size_t positions = place_.size();
    std::vector<float> fit(headings_ * positions);
    std::vector<float> average(positions, 0.0F);
    std::vector<uint32_t> sum;
    const float scale = 1.0F / (255.0F * static_cast<float>(count));
    for (size_t heading = 0; heading < headings_; ++heading) {
      const size_t first = heading * points_;
      add_at_all_positions(&turned_[first], &flat_[first], count, sum);
      float * row = &fit[heading * positions];
      for (size_t i = 0; i < positions; ++i) row[i] = static_cast<float>(sum[i]) * scale;
      for (size_t i = 0; i < positions; ++i) average[i] += row[i];
    }
    for (auto & value : average) value /= static_cast<float>(headings_);
    return {std::move(fit), std::move(average)};
  }

  /// The same average for all points: every point at two of the headings. The average of the few
  /// points would not do, their distances differ from those of all points.
  std::vector<double> average_of_all_headings() const
  {
    std::vector<size_t> from;
    for (size_t point = 0; point < points_; ++point) {
      from.push_back(point % headings_ * points_ + point);
      from.push_back((point + headings_ / 2) % headings_ * points_ + point);
    }
    // Near ones in memory after each other
    std::sort(from.begin(), from.end(), [&](const size_t a, const size_t b) {
      const float za = std::floor(turned_[a].z());
      const float zb = std::floor(turned_[b].z());
      return za != zb ? za < zb : flat_[a] < flat_[b];
    });
    std::vector<Eigen::Vector3f> points;
    std::vector<int32_t> flat;
    for (const auto i : from) {
      points.push_back(turned_[i]);
      flat.push_back(flat_[i]);
    }
    std::vector<uint32_t> sum;
    add_at_all_positions(points.data(), flat.data(), points.size(), sum);
    std::vector<double> average;
    for (const auto value : sum) {
      average.push_back(value / (255.0 * static_cast<double>(points.size())));
    }
    return average;
  }

  /// Update the value of the chosen positions with the first points of the scan
  void rate(
    const size_t heading, const size_t count, const std::vector<double> & average,
    std::vector<uint32_t> & chosen, std::vector<double> & value) const
  {
    std::sort(chosen.begin(), chosen.end());  // the same kind after each other
    std::vector<int32_t> cells;
    std::vector<int32_t> places;
    std::vector<uint32_t> sum;
    for (size_t begin = 0, end = 0; begin < chosen.size(); begin = end) {
      const size_t kind = kind_of_[chosen[begin]];
      places.clear();
      for (; end < chosen.size() && kind_of_[chosen[end]] == kind; ++end) {
        places.push_back(place_[chosen[end]]);
      }
      const size_t first = heading * points_;
      find_cells(kinds_[kind], &turned_[first], &flat_[first], count, cells);
      sum.assign(places.size(), 0);
      add_cells(cells, places.data(), places.size(), sum.data());
      for (size_t i = begin; i < end; ++i) {
        const double mean = average[chosen[i]];
        const double fit = sum[i - begin] / (255.0 * static_cast<double>(count));
        value[chosen[i]] = (fit - mean) / std::max(1.0 - mean, 1e-3);
      }
    }
  }

  const uint8_t * grid_;
  int32_t level_;  // stride in z
  float limit_;    // [cells] in z
  size_t points_;
  size_t headings_;
  const std::vector<Eigen::Vector3f> & turned_;
  std::vector<int32_t> flat_;  // grid index of the turned points in x and y

  std::vector<Kind> kinds_;
  // For every position, sorted by kind:
  std::vector<int32_t> place_;     // grid index
  std::vector<uint32_t> number_;   // in the block
  std::vector<uint32_t> kind_of_;  // in kinds_
};
}  // namespace

Pose Start::pose() const
{
  const Eigen::Vector2d heading(std::cos(yaw), std::sin(yaw));
  const Eigen::Vector3d up =
    Eigen::Vector3d(-position.slope.x(), -position.slope.y(), 1.0).normalized();
  const Eigen::Vector3d ahead =
    Eigen::Vector3d(heading.x(), heading.y(), position.slope.dot(heading)).normalized();
  Pose pose;
  pose.rotation << ahead, up.cross(ahead), up;
  pose.translation = position.point;
  return pose;
}

Likelihood make_likelihood(
  const std::vector<Position> & positions, const std::vector<Eigen::Vector3i> & map_cells,
  const double coarse_range, const MatchingParameters & params)
{
  Eigen::Vector3i low = to_cell(positions.front().point, params.cell);
  Eigen::Vector3i high = low;
  for (const auto & position : positions) {
    const Eigen::Vector3i cell = to_cell(position.point, params.cell);
    low = low.cwiseMin(cell);
    high = high.cwiseMax(cell);
  }
  const int reach = static_cast<int>(std::ceil(coarse_range / params.cell)) + 1;
  low.array() -= reach;
  high.array() += reach;

  const int blur = params.blur_cells;
  Likelihood result;
  result.low = low.array() - blur;
  const Eigen::Vector3i shape = (high - low).array() + 1 + 2 * blur;
  result.strides = {shape.y(), 1, shape.x() * shape.y()};
  result.values.assign(static_cast<size_t>(result.strides.z()) * shape.z(), 0);

  std::vector<std::pair<int32_t, uint8_t>> around;  // offset in the grid and value
  for (int x = -blur; x <= blur; ++x) {
    for (int y = -blur; y <= blur; ++y) {
      for (int z = -blur; z <= blur; ++z) {
        const Eigen::Vector3i offset(x, y, z);
        const double distance = offset.cast<double>().norm() * params.cell / params.sigma;
        const auto value =
          static_cast<uint8_t>(std::lround(255.0 * std::exp(-distance * distance)));
        // Values up to 2 change nothing, but are more than half of the cells
        if (value > 2) around.emplace_back(offset.dot(result.strides), value);
      }
    }
  }
  const auto first = std::lower_bound(
    map_cells.begin(), map_cells.end(), low.x(),
    [](const auto & cell, const int x) { return cell.x() < x; });
  for (auto cell = first; cell != map_cells.end() && cell->x() <= high.x(); ++cell) {
    if ((cell->array() < low.array()).any() || (cell->array() > high.array()).any()) continue;
    uint8_t * here = &result.values[result.index(*cell)];
    for (const auto & [offset, value] : around) here[offset] = std::max(here[offset], value);
  }
  return result;
}

TurnedScan::TurnedScan(const Points & scan, const MatchingParameters & params) : points(scan.size())
{
  for (double yaw = 0.0; yaw < 360.0 - 1e-6; yaw += params.yaw_step) yaws.push_back(radians(yaw));
  turned.reserve(yaws.size() * points);
  for (const double yaw : yaws) {
    const Eigen::Matrix3d turn =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() / params.cell;
    for (const auto & point : scan) turned.push_back((turn * point).cast<float>());
  }
}

std::vector<Start> coarse_search(
  const std::vector<Position> & positions, const Likelihood & likelihood, const TurnedScan & scan,
  const bool tilted, const double coarse_range, const MatchingParameters & params)
{
  BlockSearch search(positions, likelihood, scan, tilted, coarse_range, params);
  const auto best = search.run(params);
  std::vector<Start> starts;
  for (size_t heading = 0; heading < best.size(); ++heading) {
    for (const auto & [value, number] : best[heading]) {
      starts.push_back({value, positions[number], scan.yaws[heading]});
    }
  }
  return starts;
}
}  // namespace autoware::lidar_pose_initializer
