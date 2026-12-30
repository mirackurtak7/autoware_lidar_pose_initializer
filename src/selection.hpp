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

#ifndef SELECTION_HPP_
#define SELECTION_HPP_

#include "search_map.hpp"

#include <string>
#include <vector>

namespace autoware::lidar_pose_initializer
{
/// When a pose is accepted
struct SelectionParameters
{
  double min_overlap;
  double min_rival_ratio;
  double min_unexplained;
  double same_pose_distance;  // [m]
  double same_pose_yaw;       // [deg]
};

bool is_same_pose(const Pose & a, const Pose & b, const SelectionParameters & params);

/**
 * @brief Why the first of the matches cannot be trusted, empty if it can.
 *
 * Every other pose must have min_rival_ratio times its misfit. The plain difference of the overlaps
 * says less: in a corridor a pose 2 m further along still explains the walls, so 0.90 against 0.78
 * is a clear result there, but 0.76 against 0.70 is not. Below min_unexplained the misfit is noise,
 * so 0.99 against 0.98 is not clear either.
 */
std::string reason_for_doubt(
  const std::vector<Match> & matches, const SelectionParameters & params);

/// For messages: position and heading
std::string to_string(const Pose & pose);
}  // namespace autoware::lidar_pose_initializer

#endif  // SELECTION_HPP_
