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

#ifndef STOP_CHECK_HPP_
#define STOP_CHECK_HPP_

#include <optional>

namespace autoware::lidar_pose_initializer
{
struct StopCheckParameters
{
  bool enabled;
  double max_speed;  // [m/s]
  double duration;   // [s] the vehicle has to stand that long
  double timeout;    // [s] older velocities do not count
};

/// Tells from the forward speed whether the vehicle stands. All times are in seconds. The yaw rate
/// is not used: not every vehicle interface fills it in reliably.
class StopCheck
{
public:
  enum class State { Unknown, Moving, Stopped };

  explicit StopCheck(const StopCheckParameters & params) : params_(params) {}
  void add(double time, double speed);
  State state(double time) const;

private:
  StopCheckParameters params_;
  std::optional<double> last_time_;
  std::optional<double> stopped_since_;
};
}  // namespace autoware::lidar_pose_initializer

#endif  // STOP_CHECK_HPP_
