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

#include <gtest/gtest.h>

#include <limits>

namespace autoware::lidar_pose_initializer
{
namespace
{
using State = StopCheck::State;

StopCheck make_check(const bool enabled = true)
{
  return StopCheck({enabled, 0.05, 1.0, 1.0});
}

/// Velocities at 10 Hz from start to end
void drive(StopCheck & check, double start, double end, double speed)
{
  const int steps = static_cast<int>((end - start) * 10.0 + 0.5);
  for (int i = 0; i <= steps; ++i) check.add(start + 0.1 * i, speed);
}
}  // namespace

TEST(StopCheck, UnknownWithoutVelocity)
{
  auto check = make_check();
  EXPECT_EQ(check.state(0.0), State::Unknown);
  drive(check, 0.0, 2.0, 0.0);
  EXPECT_EQ(check.state(2.0), State::Stopped);
  EXPECT_EQ(check.state(3.5), State::Unknown);
}

TEST(StopCheck, HasToStandForTheDuration)
{
  auto check = make_check();
  drive(check, 0.0, 2.0, 1.0);
  EXPECT_EQ(check.state(2.0), State::Moving);
  drive(check, 2.1, 2.6, 0.0);
  EXPECT_EQ(check.state(2.6), State::Moving);
  drive(check, 2.7, 3.2, 0.0);
  EXPECT_EQ(check.state(3.2), State::Stopped);
  check.add(3.3, 0.2);
  EXPECT_EQ(check.state(3.3), State::Moving);
}

TEST(StopCheck, BackwardsAndNanAreMoving)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto backwards = make_check();
  drive(backwards, 0.0, 2.0, -0.5);
  EXPECT_EQ(backwards.state(2.0), State::Moving);
  auto broken = make_check();
  drive(broken, 0.0, 2.0, nan);
  EXPECT_EQ(broken.state(2.0), State::Moving);
}

TEST(StopCheck, GapStartsAgain)
{
  auto check = make_check();
  drive(check, 0.0, 2.0, 0.0);
  check.add(5.0, 0.0);
  EXPECT_EQ(check.state(5.0), State::Moving);
}

TEST(StopCheck, DisabledIsAlwaysStopped)
{
  auto check = make_check(false);
  drive(check, 0.0, 2.0, 3.0);
  EXPECT_EQ(check.state(2.0), State::Stopped);
}
}  // namespace autoware::lidar_pose_initializer
