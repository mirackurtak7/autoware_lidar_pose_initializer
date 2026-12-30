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

#ifndef SCAN_HPP_
#define SCAN_HPP_

#include "matching_parameters.hpp"
#include "types.hpp"

#include <array>
#include <vector>

namespace autoware::lidar_pose_initializer
{
/// How far the lidar sees in every direction, in steps of one degree
class Panorama
{
public:
  /// Points relative to the lidar
  explicit Panorama(const Points & points);

  /// Distance to the nearest point in the direction of this one or next to it, infinite if none
  double distance(const Eigen::Vector3d & direction) const { return distance_[pixel(direction)]; }

private:
  static constexpr int width = 360;
  static constexpr int height = 181;
  static size_t pixel(const Eigen::Vector3d & direction);

  std::vector<double> distance_;
};

/**
 * @brief The rotation that levels the scan of a vehicle that is tilted against the ground.
 *
 * With a wheel on a kerb the ground around rises above floor_height and looks like walls. The
 * ground is the plane near the vehicle with the most points. Without a clear one, or when it is
 * tilted no more than usual, the scan stays as it is.
 */
Eigen::Matrix3d levelling(const Points & points, const MatchingParameters & params);

/// Height of every point above the lowest one around it
std::vector<double> ground_clearance(const Points & points, const MatchingParameters & params);

/**
 * @brief Which points belong to vehicles and people, moving or not: the map has others.
 *
 * These are the groups that are no larger than a vehicle and have nothing above them.
 */
std::vector<bool> find_road_users(
  const Points & points, const std::vector<double> & clearance, const MatchingParameters & params);

/// In how many of 36 directions at least count points above height are within reach. Vehicles and
/// people do not count.
int directions_with_structure(
  const Points & points, double reach, double height, int count, const MatchingParameters & params);

/// The thinned parts of a scan (points in base_link) that the search uses. Throws
/// std::invalid_argument if too little is above the floor.
struct Scan
{
  Scan(
    const Points & points, const Ranges & ranges, const Eigen::Matrix3d & level,
    const MatchingParameters & params);

  Eigen::Vector3d viewpoint;  // of the lidar
  Panorama view;
  Points coarse;   // for the coarse search
  Points rated;    // for the overlap: everything above the floor
  Points aligned;  // for the ICP: the same and some floor
  Points dense;    // for the alignment to the surfaces

private:
  // The panorama includes vehicles and people: they hide what is behind them
  static Points relative_to(
    const Points & points, const Eigen::Matrix3d & level, const Eigen::Vector3d & viewpoint);
};
}  // namespace autoware::lidar_pose_initializer

#endif  // SCAN_HPP_
