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

#ifndef COARSE_SEARCH_HPP_
#define COARSE_SEARCH_HPP_

#include "matching_parameters.hpp"
#include "types.hpp"

#include <cstdint>
#include <vector>

namespace autoware::lidar_pose_initializer
{
/// Where the vehicle may stand
struct Position
{
  Eigen::Vector3d point;
  Eigen::Vector2d slope;  // how much the ground rises in x and y
};

/// A result of the coarse search, to be aligned
struct Start
{
  double value;  // the higher the better
  Position position;
  double yaw;

  /// Pose of a vehicle that stands on the slope
  Pose pose() const;
};

/// Grid around a block of positions: 255 where the map has a point, less next to it
struct Likelihood
{
  Eigen::Vector3i low;
  // Neighbours in y lie next to each other in memory: the positions of a block are at about the
  // same height, so for each scan point they read from a few pieces of memory.
  Eigen::Vector3i strides;
  // One byte per cell fits better into the CPU cache than floats
  std::vector<uint8_t> values;

  int32_t index(const Eigen::Vector3i & cell) const { return (cell - low).dot(strides); }
};

/**
 * @param positions of the block
 * @param map_cells cells with map points, sorted by x
 */
Likelihood make_likelihood(
  const std::vector<Position> & positions, const std::vector<Eigen::Vector3i> & map_cells,
  double coarse_range, const MatchingParameters & params);

/// The scan points in all headings, in cells
struct TurnedScan
{
  TurnedScan(const Points & points, const MatchingParameters & params);

  std::vector<double> yaws;
  size_t points;
  std::vector<Eigen::Vector3f> turned;  // [heading * points + point]
};

/**
 * @brief Rate all headings at all positions of a block and return the best ones of each heading.
 *
 * Between trees and bushes every scan lies partly on the map, whatever its heading. So the value is
 * how much better a heading is than the average of all headings at that position.
 * @param tilted whether the vehicle is tilted like the ground or upright
 */
std::vector<Start> coarse_search(
  const std::vector<Position> & positions, const Likelihood & likelihood, const TurnedScan & scan,
  bool tilted, double coarse_range, const MatchingParameters & params);
}  // namespace autoware::lidar_pose_initializer

#endif  // COARSE_SEARCH_HPP_
