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

#ifndef TEST_PARAMETERS_HPP_
#define TEST_PARAMETERS_HPP_

#include "matching_parameters.hpp"

namespace autoware::lidar_pose_initializer
{
/// The values of config/lidar_pose_initializer.param.yaml
inline MatchingParameters test_parameters()
{
  MatchingParameters params{};
  params.threads = 3;
  params.voxel = 0.3;
  params.floor_height = 0.3;
  params.floor_cell = 1.0;
  params.object_range = 25.0;
  params.object_cell = 0.5;
  params.object_length = 8.0;
  params.object_width = 3.0;
  params.object_height = 3.2;
  params.level_range = 10.0;
  params.level_distance = 0.1;
  params.level_share = 0.4;
  params.level_tilt_min = 2.0;
  params.level_tilt_max = 15.0;
  params.fine_points = 1500;
  params.floor_points = 500;
  params.min_scan_points = 50;
  params.min_map_points = 100;
  params.spacing_samples = 2000;
  params.cell = 0.4;
  params.yaw_step = 4.0;
  params.search_depth = 0.2;
  params.height_steps = 4;
  params.slope_range = 3.0;
  params.slope_step = 0.02;
  params.sigma = 0.4;
  params.blur_cells = 2;
  params.position_step = 2;
  params.block = 40.0;
  params.screening_points = 30;
  params.screened_positions = 200;
  params.middle_points = 150;
  params.middle_positions = 30;
  params.coarse_points = 600;
  params.kept_positions = 8;
  params.block_starts = 8;
  params.viewpoint_height = 1.9;
  params.ray_range = 25.0;
  params.ray_margin = 1.0;
  params.ray_weight = 2.0;
  params.icp_starts = 100;
  params.icp_starts_confirm = 20;
  params.start_fit = 0.3;
  params.start_ray_weight = 0.5;
  params.start_distance = 0.9;
  params.start_yaw = 9.0;
  params.icp_iterations = 25;
  params.icp_gate_first = 1.0;
  params.icp_gate_last = 0.3;
  params.min_icp_points = 20;
  params.plane_points = 4000;
  params.plane_neighbours = 8;
  params.plane_reach = 1.2;
  params.plane_iterations = 20;
  params.plane_gate_first = 0.5;
  params.plane_gate_last = 0.15;
  params.plane_softness = 0.05;
  params.plane_max_move = 0.5;
  params.nudge = 0.5;
  params.nudge_rounds = 6;
  params.rival_distance = 2.0;
  params.rival_yaw = 10.0;
  return params;
}
}  // namespace autoware::lidar_pose_initializer

#endif  // TEST_PARAMETERS_HPP_
