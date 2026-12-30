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

#include "scan.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <limits>
#include <random>
#include <stdexcept>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::lidar_pose_initializer
{
namespace
{
constexpr double infinity = std::numeric_limits<double>::infinity();

/// Square cells around the points, seen from above
class Grid
{
public:
  Grid(const Points & points, const double size) : size_(size)
  {
    low_ = Eigen::Vector2d::Constant(infinity);
    Eigen::Vector2d high = -low_;
    for (const auto & point : points) {
      low_ = low_.cwiseMin(point.head<2>());
      high = high.cwiseMax(point.head<2>());
    }
    low_ = (low_ / size_).array().floor();
    nx = static_cast<int>(std::floor(high.x() / size_) - low_.x()) + 1;
    ny = static_cast<int>(std::floor(high.y() / size_) - low_.y()) + 1;
  }

  size_t count() const { return static_cast<size_t>(nx) * ny; }

  size_t index(const Eigen::Vector3d & point) const
  {
    const auto x = static_cast<size_t>(std::floor(point.x() / size_) - low_.x());
    const auto y = static_cast<size_t>(std::floor(point.y() / size_) - low_.y());
    return x * ny + y;
  }

  /// Call use(index) for a cell and the up to 8 cells around it
  template <class Use>
  void for_each_around(const size_t cell, const Use & use) const
  {
    const int x = static_cast<int>(cell / ny);
    const int y = static_cast<int>(cell % ny);
    for (int i = std::max(x - 1, 0); i <= std::min(x + 1, nx - 1); ++i) {
      for (int j = std::max(y - 1, 0); j <= std::min(y + 1, ny - 1); ++j) {
        use(static_cast<size_t>(i) * ny + j);
      }
    }
  }

private:
  double size_;
  Eigen::Vector2d low_;
  int nx;
  int ny;
};

/// One point per voxel, so that near surfaces do not dominate, and at most count points in random
/// order: the first ones are a sample of all.
Points thin(const Points & points, const double voxel, const int count, std::mt19937 & random)
{
  std::unordered_set<uint64_t> taken;
  Points kept;
  for (const auto & point : points) {
    if (taken.insert(cell_key(to_cell(point, voxel))).second) kept.push_back(point);
  }
  std::shuffle(kept.begin(), kept.end(), random);
  if (kept.size() > static_cast<size_t>(count)) kept.resize(count);
  return kept;
}

Points rotated(const Points & points, const Eigen::Matrix3d & rotation)
{
  Points result;
  result.reserve(points.size());
  for (const auto & point : points) result.push_back(rotation * point);
  return result;
}

/// Whether the points (x, y) fit into length x width along their main axes
bool fits_into(const std::vector<Eigen::Vector2d> & points, const double length, const double width)
{
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto & point : points) mean += point;
  mean /= static_cast<double>(points.size());
  Eigen::Matrix2d scatter = Eigen::Matrix2d::Zero();
  for (const auto & point : points) scatter += (point - mean) * (point - mean).transpose();
  const Eigen::Matrix2d axes =
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(scatter).eigenvectors();
  Eigen::Vector2d low = Eigen::Vector2d::Constant(infinity);
  Eigen::Vector2d high = -low;
  for (const auto & point : points) {
    const Eigen::Vector2d along = axes.transpose() * (point - mean);
    low = low.cwiseMin(along);
    high = high.cwiseMax(along);
  }
  const Eigen::Vector2d size = high - low;  // the axis of the larger scatter comes last
  return size.y() <= length && size.x() <= width;
}
}  // namespace

Panorama::Panorama(const Points & points)
{
  std::vector<double> nearest(width * height, infinity);
  for (const auto & point : points) {
    double & distance = nearest[pixel(point)];
    distance = std::min(distance, point.norm());
  }
  distance_.assign(width * height, infinity);
  for (int x = 0; x < width; ++x) {
    for (int y = 0; y < height; ++y) {
      double & distance = distance_[x * height + y];
      for (int i = x + width - 1; i <= x + width + 1; ++i) {
        for (int j = std::max(y - 1, 0); j <= std::min(y + 1, height - 1); ++j) {
          distance = std::min(distance, nearest[i % width * height + j]);
        }
      }
    }
  }
}

size_t Panorama::pixel(const Eigen::Vector3d & direction)
{
  constexpr double degrees = 180.0 / M_PI;
  const int azimuth = static_cast<int>(std::atan2(direction.y(), direction.x()) * degrees);
  const double sine = direction.z() / std::max(direction.norm(), 1e-6);
  const int elevation = static_cast<int>(std::asin(std::clamp(sine, -1.0, 1.0)) * degrees + 90.0);
  return static_cast<size_t>((azimuth + width) % width) * height + elevation;
}

Eigen::Matrix3d levelling(const Points & points, const MatchingParameters & params)
{
  constexpr int tries = 300;
  const Eigen::Matrix3d as_it_is = Eigen::Matrix3d::Identity();
  std::mt19937 random(0);
  Points near;
  for (const auto & point : points) {
    if (point.head<2>().norm() <= params.level_range) near.push_back(point);
  }
  near = thin(near, params.voxel, params.fine_points, random);
  if (near.size() < static_cast<size_t>(params.min_scan_points)) return as_it_is;

  const auto on_plane = [&](const Eigen::Vector3d & normal, const double offset) {
    Points result;
    for (const auto & point : near) {
      if (std::abs(normal.dot(point) - offset) <= params.level_distance) result.push_back(point);
    }
    return result;
  };
  std::uniform_int_distribution<size_t> any(0, near.size() - 1);
  Points ground;
  for (int i = 0; i < tries; ++i) {
    const Eigen::Vector3d corner = near[any(random)];
    const Eigen::Vector3d a = near[any(random)] - corner;
    const Eigen::Vector3d b = near[any(random)] - corner;
    Eigen::Vector3d normal = a.cross(b);
    if (normal.norm() <= 1.0) continue;  // [m2] close to each other or in line: no plane
    normal.normalize();
    if (std::abs(normal.z()) < std::cos(radians(params.level_tilt_max))) continue;
    Points found = on_plane(normal, normal.dot(corner));
    if (found.size() > ground.size()) ground = std::move(found);
  }
  if (static_cast<double>(ground.size()) < params.level_share * static_cast<double>(near.size())) {
    return as_it_is;
  }
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto & point : ground) mean += point;
  mean /= static_cast<double>(ground.size());
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (const auto & point : ground) scatter += (point - mean) * (point - mean).transpose();
  Eigen::Vector3d up =
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(scatter).eigenvectors().col(0);
  if (up.z() < 0.0) up = -up;
  if (up.z() > std::cos(radians(params.level_tilt_min))) return as_it_is;
  return Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

std::vector<double> ground_clearance(const Points & points, const MatchingParameters & params)
{
  std::vector<double> clearance(points.size());
  if (points.empty()) return clearance;
  const Grid grid(points, params.floor_cell);
  std::vector<double> lowest(grid.count(), infinity);
  for (const auto & point : points) {
    double & height = lowest[grid.index(point)];
    height = std::min(height, point.z());
  }
  std::vector<double> lowest_around(grid.count(), infinity);
  for (size_t cell = 0; cell < grid.count(); ++cell) {
    grid.for_each_around(cell, [&](const size_t other) {
      lowest_around[cell] = std::min(lowest_around[cell], lowest[other]);
    });
  }
  for (size_t i = 0; i < points.size(); ++i) {
    clearance[i] = points[i].z() - lowest_around[grid.index(points[i])];
  }
  return clearance;
}

std::vector<bool> find_road_users(
  const Points & points, const std::vector<double> & clearance, const MatchingParameters & params)
{
  std::vector<bool> found(points.size(), false);
  if (params.object_height == 0.0 || points.empty()) return found;
  const Grid grid(points, params.object_cell);
  std::vector<std::vector<uint32_t>> members(grid.count());  // points at the height of a vehicle
  std::vector<bool> covered(grid.count(), false);
  for (size_t i = 0; i < points.size(); ++i) {
    if (clearance[i] > params.floor_height && clearance[i] <= params.object_height) {
      members[grid.index(points[i])].push_back(i);
    } else if (  // A wall or a trunk goes on above
      clearance[i] > params.object_height && clearance[i] <= 2.0 * params.object_height) {
      covered[grid.index(points[i])] = true;
    }
  }
  std::vector<bool> visited(grid.count(), false);
  for (size_t start = 0; start < grid.count(); ++start) {
    if (visited[start] || members[start].empty()) continue;
    std::vector<size_t> group{start};
    visited[start] = true;
    size_t covered_cells = 0;
    std::vector<Eigen::Vector2d> flat;
    for (size_t i = 0; i < group.size(); ++i) {
      const size_t cell = group[i];
      covered_cells += covered[cell];
      for (const auto member : members[cell]) flat.push_back(points[member].head<2>());
      grid.for_each_around(cell, [&](const size_t other) {
        if (visited[other] || members[other].empty()) return;
        visited[other] = true;
        group.push_back(other);
      });
    }
    // Leave a little room for a mirror, a hand or a branch
    if (static_cast<double>(covered_cells) > 0.2 * static_cast<double>(group.size())) continue;
    if (!fits_into(flat, params.object_length, params.object_width)) continue;
    for (const auto cell : group) {
      for (const auto member : members[cell]) {
        // Far away the points are so sparse that pieces of a building look like that too
        found[member] = points[member].head<2>().norm() <= params.object_range;
      }
    }
  }
  return found;
}

int directions_with_structure(
  const Points & points, const double reach, const double height, const int count,
  const MatchingParameters & params)
{
  const Points level = rotated(points, levelling(points, params));
  const auto road_users = find_road_users(level, ground_clearance(level, params), params);
  std::array<int, 36> seen{};
  for (size_t i = 0; i < level.size(); ++i) {
    const auto & point = level[i];
    if (road_users[i] || point.z() <= height || point.head<2>().norm() > reach) continue;
    const double turns = std::atan2(point.y(), point.x()) / (2.0 * M_PI);  // -0.5 to 0.5
    ++seen[static_cast<int>(std::floor(turns * 36.0) + 36) % 36];
  }
  return static_cast<int>(
    std::count_if(seen.begin(), seen.end(), [&](const int n) { return n >= count; }));
}

Points Scan::relative_to(
  const Points & points, const Eigen::Matrix3d & level, const Eigen::Vector3d & viewpoint)
{
  Points result = rotated(points, level);
  for (auto & point : result) point -= viewpoint;
  return result;
}

Scan::Scan(
  const Points & points, const Ranges & ranges, const Eigen::Matrix3d & level,
  const MatchingParameters & params)
: viewpoint(0.0, 0.0, params.viewpoint_height), view(relative_to(points, level, viewpoint))
{
  Points inside;
  std::vector<bool> high;  // above the floor, as seen before the levelling
  for (const auto & point : points) {
    const Eigen::Vector3d turned = level * point;
    if (turned.head<2>().norm() > ranges.scan || std::abs(turned.z()) > ranges.coarse) continue;
    inside.push_back(turned);
    high.push_back(point.z() > params.floor_height);
  }
  const auto clearance = ground_clearance(inside, params);
  const auto road_users = find_road_users(inside, clearance, params);
  Points near;
  Points structure;
  Points floor;
  Points all;
  for (size_t i = 0; i < inside.size(); ++i) {
    const auto & point = inside[i];
    if (!high[i]) floor.push_back(point);
    if (road_users[i]) continue;
    all.push_back(point);
    if (high[i]) structure.push_back(point);
    // Ground that rises above floor_height fits every road: it must not choose the candidates
    if (
      std::min(point.z(), clearance[i]) > params.floor_height &&
      point.head<2>().norm() <= ranges.coarse) {
      near.push_back(point);
    }
  }
  std::mt19937 random(0);
  coarse = thin(near, params.voxel, params.coarse_points, random);
  if (std::min(coarse.size(), structure.size()) < static_cast<size_t>(params.min_scan_points)) {
    throw std::invalid_argument("the scan has too few points above the floor");
  }
  rated = thin(structure, params.voxel, params.fine_points, random);
  aligned = thin(floor, params.voxel, params.floor_points, random);
  aligned.insert(aligned.begin(), rated.begin(), rated.end());
  dense = thin(all, params.voxel, params.plane_points, random);
}
}  // namespace autoware::lidar_pose_initializer
