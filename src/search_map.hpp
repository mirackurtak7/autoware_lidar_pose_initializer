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

#ifndef SEARCH_MAP_HPP_
#define SEARCH_MAP_HPP_

#include "coarse_search.hpp"
#include "map_index.hpp"
#include "matching_parameters.hpp"
#include "scan.hpp"
#include "types.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace autoware::lidar_pose_initializer
{
/// A pose of the vehicle and how well the scan fits there
struct Match
{
  double overlap;  // fraction of the scan (without the floor) that lies on the map
  double rays;     // ray_weight x fraction of the map in view that the lidar rays pass through
  Pose pose;

  /// What speaks against this pose: 0 is a perfect one
  double misfit() const { return 1.0 - overlap + rays; }
};

/// The point cloud map around one or many centers, prepared for finding the pose of a scan
class SearchMap
{
public:
  /**
   * @param map_points points of the map
   * @param centers the scan is searched within radius of all of them
   * @param ranges the longest ranges of a later search
   * @throw std::invalid_argument if there is no map
   */
  SearchMap(
    const Points & map_points, const Points & centers, double radius, const Ranges & ranges,
    const MatchingParameters & params);

  /// Typical distance between neighbouring map points
  double spacing() const { return spacing_; }

  /**
   * @brief Find the best pose of a scan and, if there is one, the best clearly different pose.
   *
   * @param points of the scan in base_link
   * @param ranges not longer than those of the constructor
   * @param inlier_distance how far a scan point may be from the map and still lie on it
   * @param starts how many results of the coarse search are aligned
   * @param on_step called again and again from several threads, may throw to stop the search
   * @throw std::invalid_argument if the scan has too little structure
   */
  std::vector<Match> search(
    const Points & points, const Ranges & ranges, double inlier_distance, int starts,
    const std::function<void()> & on_step = []() {}) const;

  /**
   * @brief How much of the map in view the lidar rays pass through at this pose, 0 to 1.
   *
   * Where the map has a wall or a tree, the lidar cannot see further. At a wrong place it does,
   * however well the scan itself lies on the map.
   */
  double rays_through_map(const Scan & scan, const Pose & pose) const;

  /// Positions to search, relative to origin()
  const std::vector<std::vector<Position>> & blocks() const { return blocks_; }
  const Eigen::Vector3d & origin() const { return origin_; }

private:
  void make_ground(const Points & points);
  void make_blocks(const Points & centers, double radius);
  bool find_ground(const Eigen::Vector3d & position, double & height) const;
  Eigen::Vector2d find_slope(const Eigen::Vector3d & position) const;

  std::vector<Start> pick_starts(std::vector<Start> starts, size_t count) const;
  std::vector<Start> rate_block(
    const std::vector<Position> & block, const TurnedScan & scan, double coarse_range) const;
  double quick_misfit(const Scan & scan, const Pose & start) const;
  Match align(const Scan & scan, const Pose & start, double inlier_distance) const;
  Pose refine(const Points & points, Pose pose) const;
  Pose settle(const Points & points, const Pose & start) const;
  std::vector<size_t> best_and_rival(const std::vector<Match> & matches) const;

  MatchingParameters params_;
  Eigen::Vector3d origin_;  // everything else is relative to it: smaller numbers, more accuracy
  std::unique_ptr<MapIndex> index_;
  std::unique_ptr<MapIndex> sparse_index_;           // fewer points, enough for the rays
  std::vector<Eigen::Vector3i> cells_;               // with map points, sorted by x
  std::vector<std::pair<uint64_t, double>> ground_;  // box and height, sorted by box
  std::vector<std::vector<Position>> blocks_;
  double spacing_;
};
}  // namespace autoware::lidar_pose_initializer

#endif  // SEARCH_MAP_HPP_
