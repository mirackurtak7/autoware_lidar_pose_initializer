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

#ifndef TYPES_HPP_
#define TYPES_HPP_

#include <Eigen/Core>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

namespace autoware::lidar_pose_initializer
{
using Points = std::vector<Eigen::Vector3d>;

/// Pose of base_link in the map
struct Pose
{
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();

  Eigen::Vector3d operator*(const Eigen::Vector3d & point) const
  {
    return rotation * point + translation;
  }
  double yaw() const { return std::atan2(rotation(1, 0), rotation(0, 0)); }
};

/// How far the scan is used
struct Ranges
{
  double scan;    // [m] in the alignment and the overlap
  double coarse;  // [m] in the coarse search
};

inline double radians(const double degrees)
{
  return degrees * M_PI / 180.0;
}

inline double angle_between(const double a, const double b)
{
  return std::abs(std::remainder(a - b, 2.0 * M_PI));
}

inline Eigen::Vector3i to_cell(const Eigen::Vector3d & point, const Eigen::Vector3d & size)
{
  return point.cwiseQuotient(size).array().floor().cast<int>();
}

inline Eigen::Vector3i to_cell(const Eigen::Vector3d & point, const double size)
{
  return to_cell(point, Eigen::Vector3d::Constant(size));
}

/// One number per cell, in the order of x, then y, then z. Valid for +-1 million cells.
inline uint64_t cell_key(const Eigen::Vector3i & cell)
{
  constexpr int64_t offset = 1 << 20;
  return static_cast<uint64_t>(cell.x() + offset) << 42 |
         static_cast<uint64_t>(cell.y() + offset) << 21 | static_cast<uint64_t>(cell.z() + offset);
}

/// Call work(i) for every i below count on several threads. Rethrows the first exception.
template <class Work>
void parallel_for(const size_t count, const int threads, const Work & work)
{
  std::atomic<size_t> next{0};
  std::exception_ptr error;
  std::mutex mutex;
  const auto run = [&]() {
    try {
      for (size_t i = next++; i < count; i = next++) work(i);
    } catch (...) {
      next = count;
      const std::lock_guard<std::mutex> lock(mutex);
      if (!error) error = std::current_exception();
    }
  };
  std::vector<std::thread> others;
  for (int i = 1; i < threads; ++i) others.emplace_back(run);
  run();
  for (auto & thread : others) thread.join();
  if (error) std::rethrow_exception(error);
}
}  // namespace autoware::lidar_pose_initializer

#endif  // TYPES_HPP_
