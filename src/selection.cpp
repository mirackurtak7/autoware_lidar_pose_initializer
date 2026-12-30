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

#include "selection.hpp"

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace autoware::lidar_pose_initializer
{
bool is_same_pose(const Pose & a, const Pose & b, const SelectionParameters & params)
{
  const Eigen::Vector3d offset = a.translation - b.translation;
  return offset.head<2>().norm() <= params.same_pose_distance &&
         angle_between(a.yaw(), b.yaw()) <= radians(params.same_pose_yaw);
}

std::string to_string(const Pose & pose)
{
  std::ostringstream text;
  text << std::fixed << std::setprecision(1) << "(" << pose.translation.x() << ", "
       << pose.translation.y() << ", " << std::setprecision(0) << pose.yaw() * 180.0 / M_PI
       << " deg)";
  return text.str();
}

std::string reason_for_doubt(const std::vector<Match> & matches, const SelectionParameters & params)
{
  if (matches.empty()) return "nothing could be evaluated";
  const Match & best = matches.front();
  std::ostringstream reason;
  reason << std::fixed << std::setprecision(2);
  if (!(best.overlap >= params.min_overlap)) {  // also if it is not a number
    reason << "best overlap " << best.overlap << " at " << to_string(best.pose) << " is below "
           << params.min_overlap;
    return reason.str();
  }
  const double needed = params.min_rival_ratio * std::max(best.misfit(), params.min_unexplained);
  for (const auto & other : matches) {
    if (is_same_pose(best.pose, other.pose, params) || other.misfit() >= needed) continue;
    reason << "ambiguous: misfit " << best.misfit() << " at " << to_string(best.pose) << ", "
           << other.misfit() << " at " << to_string(other.pose);
    return reason.str();
  }
  return "";
}
}  // namespace autoware::lidar_pose_initializer
