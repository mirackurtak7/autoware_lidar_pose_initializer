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

#include "stop_check.hpp"

#include <cmath>

namespace autoware::lidar_pose_initializer
{
void StopCheck::add(const double time, const double speed)
{
  // Nobody knows what the vehicle did in a gap
  if (last_time_ && time - *last_time_ > params_.timeout) stopped_since_.reset();
  last_time_ = time;
  // Written so that NaN counts as moving
  const bool is_slow = std::abs(speed) <= params_.max_speed;
  if (!is_slow) {
    stopped_since_.reset();
  } else if (!stopped_since_) {
    stopped_since_ = time;
  }
}

StopCheck::State StopCheck::state(const double time) const
{
  if (!params_.enabled) return State::Stopped;
  if (!last_time_ || time - *last_time_ > params_.timeout) return State::Unknown;
  const bool is_stopped = stopped_since_ && time - *stopped_since_ >= params_.duration;
  return is_stopped ? State::Stopped : State::Moving;
}
}  // namespace autoware::lidar_pose_initializer
