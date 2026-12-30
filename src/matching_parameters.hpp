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

#ifndef MATCHING_PARAMETERS_HPP_
#define MATCHING_PARAMETERS_HPP_

namespace autoware::lidar_pose_initializer
{
/// The "matching" section of the parameter file, which explains the values.
struct MatchingParameters
{
  int threads;

  // Preparation of the scan
  double voxel;
  double floor_height;
  double floor_cell;
  double object_range;
  double object_cell;
  double object_length;
  double object_width;
  double object_height;
  double level_range;
  double level_distance;
  double level_share;
  double level_tilt_min;
  double level_tilt_max;
  int fine_points;
  int floor_points;
  int min_scan_points;
  int min_map_points;
  int spacing_samples;

  // Coarse search
  double cell;
  double yaw_step;
  double search_depth;
  int height_steps;
  double slope_range;
  double slope_step;
  double sigma;
  int blur_cells;
  int position_step;
  double block;
  int screening_points;
  int screened_positions;
  int middle_points;
  int middle_positions;
  int coarse_points;
  int kept_positions;

  // Rays
  int block_starts;
  double viewpoint_height;
  double ray_range;
  double ray_margin;
  double ray_weight;

  // Fine alignment
  int icp_starts;
  int icp_starts_confirm;
  double start_fit;
  double start_ray_weight;
  double start_distance;
  double start_yaw;
  int icp_iterations;
  double icp_gate_first;
  double icp_gate_last;
  int min_icp_points;
  int plane_points;
  int plane_neighbours;
  double plane_reach;
  int plane_iterations;
  double plane_gate_first;
  double plane_gate_last;
  double plane_softness;
  double plane_max_move;
  double nudge;
  int nudge_rounds;
  double rival_distance;
  double rival_yaw;
};
}  // namespace autoware::lidar_pose_initializer

#endif  // MATCHING_PARAMETERS_HPP_
