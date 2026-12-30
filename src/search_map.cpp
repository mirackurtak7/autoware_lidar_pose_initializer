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

#include "search_map.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::lidar_pose_initializer
{
namespace
{
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

const Eigen::Vector3d ground_box(1.2, 1.2, 0.4);  // [m]

double median(std::vector<double> values)
{
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

/// Value of step i when going from first to last
double between(const double first, const double last, const int i, const int steps)
{
  return steps < 2 ? first : first + (last - first) * i / (steps - 1);
}

/// The first point of every cell
Points one_per_cell(const Points & points, const double size)
{
  std::unordered_set<uint64_t> taken;
  Points kept;
  for (const auto & point : points) {
    if (taken.insert(cell_key(to_cell(point, size))).second) kept.push_back(point);
  }
  return kept;
}

/// Sort by cell and remove the duplicates
void make_unique(std::vector<Eigen::Vector3i> & cells)
{
  std::sort(cells.begin(), cells.end(), [](const auto & a, const auto & b) {
    return cell_key(a) < cell_key(b);
  });
  cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
}
}  // namespace

SearchMap::SearchMap(
  const Points & map_points, const Points & centers, const double radius, const Ranges & ranges,
  const MatchingParameters & params)
: params_(params)
{
  if (centers.empty()) throw std::invalid_argument("there is nowhere to search");
  origin_ =
    std::accumulate(centers.begin(), centers.end(), Eigen::Vector3d(Eigen::Vector3d::Zero())) /
    static_cast<double>(centers.size());
  Points near_centers;
  Points flat_centers;
  for (const auto & center : centers) {
    near_centers.push_back(center - origin_);
    flat_centers.emplace_back(near_centers.back().x(), near_centers.back().y(), 0.0);
  }

  // Take the map points around the centers
  const MapIndex center_index(flat_centers, 20.0);
  std::map<std::pair<double, double>, double> height_of_center;
  for (const auto & center : near_centers) height_of_center[{center.x(), center.y()}] = center.z();
  const double farthest = radius + ranges.scan;
  // Ground is only needed where the vehicle can stand. A slope looks slope_range further.
  const double ground_reach = radius + params.slope_range + 4.0;  // [m] cells, tiles and boxes
  std::vector<double> distance(map_points.size(), -1.0);  // from the nearest center, -1: not used
  constexpr size_t part = 10000;
  parallel_for(map_points.size() / part + 1, params.threads, [&](const size_t number) {
    const size_t end = std::min(map_points.size(), (number + 1) * part);
    for (size_t i = number * part; i < end; ++i) {
      const Eigen::Vector3d point = map_points[i] - origin_;
      const Eigen::Vector3d flat(point.x(), point.y(), 0.0);
      Neighbour center;
      for (double limit = std::min(20.0, farthest);; limit = std::min(2.0 * limit, farthest)) {
        center = center_index.nearest(flat, limit);
        if (center.index >= 0 || limit == farthest) break;
      }
      if (center.index < 0) continue;
      const auto & found = center_index.points()[center.index];
      const double height = height_of_center.at({found.x(), found.y()});
      if (std::abs(point.z() - height) <= ranges.coarse) {
        distance[i] = std::sqrt(center.squared_distance);
      }
    }
  });
  Points points;
  Points near;
  for (size_t i = 0; i < map_points.size(); ++i) {
    if (distance[i] < 0.0) continue;
    points.push_back(map_points[i] - origin_);
    if (distance[i] <= ground_reach) near.push_back(points.back());
  }
  if (points.size() < static_cast<size_t>(params.min_map_points)) {
    throw std::invalid_argument("there is no map here");
  }

  const std::vector<std::function<void()>> preparations = {
    [&]() {
      index_ = std::make_unique<MapIndex>(points, 0.5);
      std::vector<double> spacings;
      const size_t step = points.size() / params.spacing_samples + 1;
      for (size_t i = 0; i < points.size(); i += step) {
        for (double limit = 0.5; limit < 1e3; limit *= 2.0) {
          const auto found = index_->nearest(points[i], limit, size_t{2});  // itself and the next
          if (found.size() < 2) continue;
          spacings.push_back(std::sqrt(found[1].squared_distance));
          break;
        }
      }
      spacing_ = spacings.empty() ? 0.0 : median(spacings);
    },
    [&]() {
      for (const auto & point : one_per_cell(points, params.cell)) {
        cells_.push_back(to_cell(point, params.cell));
      }
      make_unique(cells_);
    },
    [&]() {
      sparse_index_ = std::make_unique<MapIndex>(one_per_cell(points, 2.0 * params.cell), 4.0);
    },
    [&]() { make_ground(near); }};
  parallel_for(preparations.size(), params.threads, [&](const size_t i) { preparations[i](); });
  make_blocks(near_centers, radius);
}

void SearchMap::make_ground(const Points & points)
{
  std::vector<std::pair<uint64_t, double>> heights;
  heights.reserve(points.size());
  for (const auto & point : points) {
    heights.emplace_back(cell_key(to_cell(point, ground_box)), point.z());
  }
  std::sort(heights.begin(), heights.end());
  for (size_t begin = 0, end = 0; begin < heights.size(); begin = end) {
    double sum = 0.0;
    for (; end < heights.size() && heights[end].first == heights[begin].first; ++end) {
      sum += heights[end].second;
    }
    if (end - begin >= 3) {
      ground_.emplace_back(heights[begin].first, sum / static_cast<double>(end - begin));
    }
  }
}

bool SearchMap::find_ground(const Eigen::Vector3d & position, double & height) const
{
  // The lowest box with points from 1.2 m below to 1.2 m above
  const Eigen::Vector3i box = to_cell(position, ground_box);
  const Eigen::Vector3i steps(0, 0, 3);
  const auto found = std::lower_bound(
    ground_.begin(), ground_.end(), cell_key(box - steps),
    [](const auto & entry, const uint64_t key) { return entry.first < key; });
  if (found == ground_.end() || found->first > cell_key(box + steps)) return false;
  height = found->second;
  return true;
}

Eigen::Vector2d SearchMap::find_slope(const Eigen::Vector3d & position) const
{
  constexpr double step = 0.6;  // [m]
  Points heights;               // of the ground around, relative to the position
  const int steps = static_cast<int>(params_.slope_range / step + 1e-6);
  for (int i = -steps; i <= steps; ++i) {
    for (int j = -steps; j <= steps; ++j) {
      const Eigen::Vector3d offset(i * step, j * step, 0.0);
      double height;
      if (offset.norm() > params_.slope_range + 1e-6) continue;
      if (!find_ground(position + offset, height)) continue;
      heights.emplace_back(offset.x(), offset.y(), height - position.z());
    }
  }
  Eigen::Vector3d plane = Eigen::Vector3d::Zero();
  for (int round = 0; round < 4 && !heights.empty(); ++round) {
    Eigen::Matrix3d normal = 1e-6 * Eigen::Matrix3d::Identity();
    Eigen::Vector3d right = Eigen::Vector3d::Zero();
    for (const auto & point : heights) {
      const Eigen::Vector3d row(point.x(), point.y(), 1.0);
      normal += row * row.transpose();
      right += row * point.z();
    }
    plane = normal.ldlt().solve(right);
    // Kerbs, walls and piles do not belong to the plane
    const auto error = [&](const Eigen::Vector3d & point) {
      return std::abs(plane.x() * point.x() + plane.y() * point.y() + plane.z() - point.z());
    };
    std::vector<double> errors;
    for (const auto & point : heights) errors.push_back(error(point));
    const double limit = std::max(0.05, 1.5 * median(errors));  // [m]
    heights.erase(
      std::remove_if(
        heights.begin(), heights.end(), [&](const auto & point) { return error(point) > limit; }),
      heights.end());
  }
  if (heights.size() < 10) return Eigen::Vector2d::Zero();
  return plane.head<2>().cwiseMax(-0.2).cwiseMin(0.2);
}

void SearchMap::make_blocks(const Points & centers, const double radius)
{
  const double cell = params_.cell;
  const int n = static_cast<int>(radius / cell);
  std::vector<Eigen::Vector3i> cells;
  for (const auto & center : centers) {
    const Eigen::Vector3i middle = (center / cell).array().round().cast<int>();
    for (int x = -n; x <= n; ++x) {
      for (int y = -n; y <= n; ++y) {
        const Eigen::Vector3i offset(x, y, 0);
        if (offset.cast<double>().norm() * cell > radius) continue;
        cells.push_back(middle + offset);
      }
    }
  }
  make_unique(cells);

  std::unordered_map<uint64_t, Eigen::Vector2d> slopes;  // one per tile of 2 x 2 m
  std::unordered_set<uint64_t> taken;  // Lanes on top of each other give the same ground twice
  std::map<std::pair<int, int>, std::vector<Position>> blocks;
  for (const auto & place : cells) {
    if ((place.x() + place.y()) % params_.position_step != 0) continue;
    Position position;
    position.point = (place.cast<double>().array() + 0.5) * cell;
    find_ground(position.point, position.point.z());
    if (!taken.insert(cell_key(to_cell(position.point, cell))).second) continue;
    const auto [slope, is_new] =
      slopes.try_emplace(cell_key(to_cell(position.point, 2.0)), Eigen::Vector2d::Zero());
    if (is_new) slope->second = find_slope(position.point);
    position.slope = slope->second;
    position.point.z() -= params_.search_depth;
    const Eigen::Vector3i block = to_cell(position.point, params_.block);
    blocks[{block.x(), block.y()}].push_back(position);
  }
  for (auto & [key, positions] : blocks) blocks_.push_back(std::move(positions));
}

double SearchMap::rays_through_map(const Scan & scan, const Pose & pose) const
{
  const Eigen::Matrix3d to_vehicle = pose.rotation.transpose();
  int known = 0;
  int passed = 0;
  sparse_index_->for_each_near(pose.translation, params_.ray_range, [&](const auto & map_point) {
    const Eigen::Vector3d offset = map_point - pose.translation;
    if (offset.head<2>().norm() > params_.ray_range) return;
    const Eigen::Vector3d point = to_vehicle * offset;
    if (point.z() <= 0.5) return;  // [m] ground
    const Eigen::Vector3d ray = point - scan.viewpoint;
    const double distance = ray.norm();
    if (distance <= 2.0 * params_.ray_margin) return;
    const double seen = scan.view.distance(ray);
    if (std::isinf(seen)) return;
    ++known;
    passed += distance + params_.ray_margin < seen;
  });
  return static_cast<double>(passed) / std::max(known, 50);  // hardly any map says nothing
}

std::vector<Start> SearchMap::pick_starts(std::vector<Start> starts, const size_t count) const
{
  std::stable_sort(
    starts.begin(), starts.end(), [](const auto & a, const auto & b) { return a.value > b.value; });
  std::vector<Start> picked;
  for (const auto & start : starts) {
    if (picked.size() == count) break;
    const bool is_duplicate = std::any_of(picked.begin(), picked.end(), [&](const auto & other) {
      const Eigen::Vector3d offset = start.position.point - other.position.point;
      return offset.head<2>().norm() <= params_.start_distance &&
             angle_between(start.yaw, other.yaw) <= radians(params_.start_yaw);
    });
    if (!is_duplicate) picked.push_back(start);
  }
  return picked;
}

std::vector<Start> SearchMap::rate_block(
  const std::vector<Position> & block, const TurnedScan & scan, const double coarse_range) const
{
  const Likelihood likelihood = make_likelihood(block, cells_, coarse_range, params_);
  std::vector<Start> starts = pick_starts(
    coarse_search(block, likelihood, scan, false, coarse_range, params_), params_.block_starts);
  // Upright and tilted like the ground: each misses places that the other finds
  const bool has_slope = std::any_of(
    block.begin(), block.end(), [](const auto & position) { return !position.slope.isZero(0.0); });
  if (has_slope) {
    const auto tilted = pick_starts(
      coarse_search(block, likelihood, scan, true, coarse_range, params_), params_.block_starts);
    starts.insert(starts.end(), tilted.begin(), tilted.end());
  }
  return starts;
}

double SearchMap::quick_misfit(const Scan & scan, const Pose & start) const
{
  double fit = 0.0;
  for (const auto & point : scan.coarse) {
    const auto found = index_->nearest(start * point, 4.0 * params_.cell);
    if (found.index < 0) continue;
    fit += std::exp(-found.squared_distance / std::pow(1.5 * params_.cell, 2));
  }
  fit /= static_cast<double>(scan.coarse.size());
  // Where the map is empty no ray passes through it. Such a start must not look good.
  const double hopeless = fit < params_.start_fit ? 1e3 : 0.0;
  // Along a wall some rays pass through it even at the right start, a few decimetres off
  return params_.start_ray_weight * rays_through_map(scan, start) - fit + hopeless;
}

Pose SearchMap::refine(const Points & points, Pose pose) const
{
  // Point-to-point ICP with a shrinking gate
  std::vector<int64_t> nearest(points.size(), -1);
  for (int i = 0; i < params_.icp_iterations; ++i) {
    const double gate =
      between(params_.icp_gate_first, params_.icp_gate_last, i, params_.icp_iterations);
    int count = 0;
    Eigen::Vector3d scan_mean = Eigen::Vector3d::Zero();
    Eigen::Vector3d map_mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d products = Eigen::Matrix3d::Zero();
    for (size_t j = 0; j < points.size(); ++j) {
      nearest[j] = index_->nearest(pose * points[j], gate, nearest[j]).index;
      if (nearest[j] < 0) continue;
      const Eigen::Vector3d & map_point = index_->points()[nearest[j]];
      ++count;
      scan_mean += points[j];
      map_mean += map_point;
      products += points[j] * map_point.transpose();
    }
    if (count < params_.min_icp_points) break;
    scan_mean /= count;
    map_mean /= count;
    const Eigen::Matrix3d covariance = products - count * scan_mean * map_mean.transpose();
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const double sign =
      (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
    pose.rotation =
      svd.matrixV() * Eigen::Vector3d(1.0, 1.0, sign).asDiagonal() * svd.matrixU().transpose();
    pose.translation = map_mean - pose.rotation * scan_mean;
  }
  return pose;
}

Pose SearchMap::settle(const Points & points, const Pose & start) const
{
  // Point-to-plane ICP. The map points are some decimetres apart. Between them refine() may stay up
  // to 0.2 m off, above all along a road. The surfaces through them are exact.
  Pose pose = start;
  for (int i = 0; i < params_.plane_iterations; ++i) {
    const double gate =
      between(params_.plane_gate_first, params_.plane_gate_last, i, params_.plane_iterations);
    // The identity keeps directions still that no plane says anything about
    Matrix6d normal_matrix = Matrix6d::Identity();
    Vector6d right = Vector6d::Zero();
    int count = 0;
    for (const auto & point : points) {
      const Eigen::Vector3d placed = pose * point;
      const auto patch =
        index_->nearest(placed, params_.plane_reach, static_cast<size_t>(params_.plane_neighbours));
      if (patch.size() < static_cast<size_t>(params_.plane_neighbours)) continue;
      Eigen::Vector3d middle = Eigen::Vector3d::Zero();
      for (const auto & neighbour : patch) middle += index_->points()[neighbour.index];
      middle /= static_cast<double>(patch.size());
      Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
      for (const auto & neighbour : patch) {
        const Eigen::Vector3d offset = index_->points()[neighbour.index] - middle;
        scatter += offset * offset.transpose();
      }
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
      const Eigen::Vector3d size = solver.eigenvalues();
      // A plane is thin and neither a line nor a bush
      if (size(0) >= 0.02 * size(2) || size(1) <= 0.05 * size(2)) continue;
      const Eigen::Vector3d normal = solver.eigenvectors().col(0);
      const double error = (placed - middle).dot(normal);
      if (std::abs(error) >= gate) continue;
      Vector6d row;
      row << (placed - pose.translation).cross(normal), normal;
      const double weight = 1.0 / std::max(1.0, std::abs(error) / params_.plane_softness);
      normal_matrix += weight * row * row.transpose();
      right -= weight * error * row;
      ++count;
    }
    if (count < params_.min_icp_points) return start;
    const Vector6d step = normal_matrix.ldlt().solve(right);
    const Eigen::Vector3d turn = step.head<3>();
    if (turn.norm() > 0.0) {
      pose.rotation = Eigen::AngleAxisd(turn.norm(), turn.normalized()) * pose.rotation;
    }
    pose.translation += step.tail<3>();
  }
  const double move = (pose.translation - start.translation).norm();
  return move > params_.plane_max_move ? start : pose;
}

Match SearchMap::align(const Scan & scan, const Pose & start, const double inlier_distance) const
{
  const Pose pose = refine(scan.aligned, start);
  const auto inliers = std::count_if(scan.rated.begin(), scan.rated.end(), [&](const auto & point) {
    return index_->nearest(pose * point, inlier_distance).index >= 0;
  });
  return {
    static_cast<double>(inliers) / static_cast<double>(scan.rated.size()),
    params_.ray_weight * rays_through_map(scan, pose), pose};
}

std::vector<size_t> SearchMap::best_and_rival(const std::vector<Match> & matches) const
{
  const auto is_better = [&](const size_t a, const size_t b) {
    return matches[a].misfit() < matches[b].misfit();
  };
  std::vector<size_t> order(matches.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), is_better);
  const Pose & best = matches[order.front()].pose;
  const auto rival = std::find_if(order.begin(), order.end(), [&](const size_t i) {
    const Pose & pose = matches[i].pose;
    return (pose.translation - best.translation).norm() > params_.rival_distance ||
           angle_between(pose.yaw(), best.yaw()) > radians(params_.rival_yaw);
  });
  if (rival == order.end()) return {order.front()};
  return {order.front(), *rival};
}

std::vector<Match> SearchMap::search(
  const Points & points, const Ranges & ranges, const double inlier_distance, const int starts,
  const std::function<void()> & on_step) const
{
  const Eigen::Matrix3d level = levelling(points, params_);
  const Scan scan(points, ranges, level, params_);
  const TurnedScan turned(scan.coarse, params_);

  // Coarse search. A list of the best results of the whole map would not do: they are only
  // comparable within a neighbourhood.
  std::vector<std::vector<Start>> of_blocks(blocks_.size());
  parallel_for(blocks_.size(), params_.threads, [&](const size_t i) {
    on_step();
    of_blocks[i] = rate_block(blocks_[i], turned, ranges.coarse);
  });
  std::vector<Start> found;
  for (const auto & block : of_blocks) found.insert(found.end(), block.begin(), block.end());

  // Each of the two ratings alone loses some places that the other one finds
  parallel_for(found.size(), params_.threads, [&](const size_t i) {
    on_step();
    found[i].value -= quick_misfit(scan, found[i].pose());
  });

  std::vector<Match> matches;
  const auto align_all = [&](const std::vector<Pose> & poses) {
    const size_t before = matches.size();
    matches.resize(before + poses.size());
    parallel_for(poses.size(), params_.threads, [&](const size_t i) {
      on_step();
      matches[before + i] = align(scan, poses[i], inlier_distance);
    });
  };
  std::vector<Pose> poses;
  for (const auto & start : pick_starts(found, starts)) poses.push_back(start.pose());
  align_all(poses);

  // ICP moves a pose by a few decimetres only and may have got stuck. The best pose and its rival
  // start again from the 8 places around them, until nothing better is near.
  std::vector<size_t> climbed;
  for (int round = 0; round < params_.nudge_rounds; ++round) {
    poses.clear();
    for (const size_t i : best_and_rival(matches)) {
      if (std::find(climbed.begin(), climbed.end(), i) != climbed.end()) continue;
      climbed.push_back(i);
      const Eigen::Vector3d up = matches[i].pose.rotation.col(2);
      for (const double x : {-params_.nudge, 0.0, params_.nudge}) {
        for (const double y : {-params_.nudge, 0.0, params_.nudge}) {
          if (x == 0.0 && y == 0.0) continue;
          poses.push_back(matches[i].pose);
          poses.back().translation += Eigen::Vector3d(x, y, -(x * up.x() + y * up.y()) / up.z());
        }
      }
    }
    if (poses.empty()) break;
    align_all(poses);
  }

  std::vector<Match> result;
  for (const size_t i : best_and_rival(matches)) result.push_back(matches[i]);
  result.front().pose = settle(scan.dense, result.front().pose);
  for (auto & match : result) {
    match.pose.translation += origin_;
    match.pose.rotation *= level;  // the search knows the levelled scan only
  }
  return result;
}
}  // namespace autoware::lidar_pose_initializer
