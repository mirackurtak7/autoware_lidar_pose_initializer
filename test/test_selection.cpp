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

#include <gtest/gtest.h>

#include <limits>

namespace autoware::lidar_pose_initializer
{
namespace
{
const SelectionParameters params{0.6, 1.3, 0.05, 0.5, 5.0};

Match make_match(const double overlap, const double x)
{
  Match match{overlap, 0.0, Pose()};
  match.pose.translation.x() = x;
  return match;
}
}  // namespace

TEST(Selection, AcceptsClearWinner)
{
  EXPECT_EQ(reason_for_doubt({make_match(0.9, 0.0)}, params), "");
  EXPECT_EQ(reason_for_doubt({make_match(0.9, 0.0), make_match(0.78, 2.0)}, params), "");
}

TEST(Selection, RejectsLowOverlap)
{
  EXPECT_NE(reason_for_doubt({}, params), "");
  EXPECT_NE(reason_for_doubt({make_match(0.59, 0.0)}, params), "");
  EXPECT_NE(
    reason_for_doubt({make_match(std::numeric_limits<double>::quiet_NaN(), 0.0)}, params), "");
}

TEST(Selection, RejectsPlacesThatLookAlike)
{
  EXPECT_NE(reason_for_doubt({make_match(0.76, 0.0), make_match(0.70, 2.0)}, params), "");
  EXPECT_NE(reason_for_doubt({make_match(0.99, 0.0), make_match(0.98, 2.0)}, params), "");
}

TEST(Selection, IgnoresTheSamePose)
{
  EXPECT_EQ(reason_for_doubt({make_match(0.76, 0.0), make_match(0.75, 0.3)}, params), "");
}
}  // namespace autoware::lidar_pose_initializer
