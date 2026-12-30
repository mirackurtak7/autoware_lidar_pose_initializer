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

#ifndef LIDAR_POSE_INITIALIZER_NODE_HPP_
#define LIDAR_POSE_INITIALIZER_NODE_HPP_

#include "matching_parameters.hpp"
#include "search_map.hpp"
#include "selection.hpp"
#include "stop_check.hpp"
#include "types.hpp"

#include <autoware_utils_diagnostics/diagnostics_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_localization_msgs/srv/initialize_localization.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_map_msgs/srv/get_partial_point_cloud_map.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace autoware::lidar_pose_initializer
{
/**
 * @brief Finds the standing vehicle on the map with the lidar and initializes the localization.
 *
 * The callbacks only store what they receive. The search runs in its own thread.
 */
class LidarPoseInitializer : public rclcpp::Node
{
public:
  explicit LidarPoseInitializer(const rclcpp::NodeOptions & options);
  ~LidarPoseInitializer() override;
  LidarPoseInitializer(const LidarPoseInitializer &) = delete;
  LidarPoseInitializer & operator=(const LidarPoseInitializer &) = delete;

private:
  using State = autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
  using Initialize = autoware_localization_msgs::srv::InitializeLocalization;
  using GetMap = autoware_map_msgs::srv::GetPartialPointCloudMap;
  using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;
  using PointCloud2 = sensor_msgs::msg::PointCloud2;
  using Trigger = std_srvs::srv::Trigger;
  using TwistStamped = geometry_msgs::msg::TwistWithCovarianceStamped;
  using Seconds = std::chrono::duration<double>;

  Seconds declare_seconds(const std::string & name);
  MatchingParameters declare_matching_parameters();
  void on_vector_map(const LaneletMapBin::ConstSharedPtr msg);
  void on_start(
    const Trigger::Request::SharedPtr request, const Trigger::Response::SharedPtr response);

  // Everything below runs in the search thread
  void run();
  void search_with_retries();
  void search_everywhere(int attempt);
  void wait_until_ready();
  void receive_clouds(bool on);
  /// Wait for a condition on the members below mutex_. Throws when the node is stopped.
  bool wait_for(Seconds timeout, const std::function<bool()> & condition);
  void check_not_initialized();
  /// Throws when the localization is initialized or the vehicle moves
  void check_search_allowed();
  StopCheck::State stop_state() const;  // the caller holds mutex_
  bool cloud_is_fresh();
  Points get_scan();
  std::unique_ptr<SearchMap> load_map(const Points & centers);
  std::vector<Match> match(
    const SearchMap & map, const Points & scan, int starts, const Ranges & ranges);
  void initialize(const Pose & pose);
  template <class Service>
  typename Service::Response::SharedPtr call(
    rclcpp::Client<Service> & client, const typename Service::Request::SharedPtr request,
    Seconds timeout);
  void report(int8_t level, const std::string & message, int attempt);

  // Parameters
  std::string map_frame_;
  std::string base_frame_;
  double search_radius_;
  double lane_spacing_;
  double level_height_;
  Ranges near_ranges_;
  Ranges far_ranges_;
  int near_directions_;
  double near_height_;
  int near_points_;
  SelectionParameters selection_;
  double inlier_distance_;
  double inlier_spacing_ratio_;
  double inlier_distance_min_;
  bool keep_map_;
  int max_attempts_;
  Seconds retry_interval_;
  Seconds pointcloud_timeout_;
  Seconds map_timeout_;
  Seconds initialize_timeout_;
  Seconds initialized_timeout_;
  Seconds other_initialization_timeout_;
  MatchingParameters matching_;

  rclcpp::Subscription<State>::SharedPtr sub_state_;
  rclcpp::Subscription<LaneletMapBin>::SharedPtr sub_vector_map_;
  rclcpp::Subscription<TwistStamped>::SharedPtr sub_twist_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_cloud_;  // only while searching
  rclcpp::Client<GetMap>::SharedPtr client_map_;
  rclcpp::Client<Initialize>::SharedPtr client_initialize_;
  rclcpp::Service<Trigger>::SharedPtr service_start_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  autoware_utils_diagnostics::DiagnosticsInterface diagnostics_;

  // Used by the search thread only
  std::unique_ptr<SearchMap> map_;
  std::vector<Match> matches_;  // of this attempt, best first

  std::mutex mutex_;  // for the members from here on
  std::condition_variable changed_;
  uint16_t state_ = State::UNKNOWN;
  StopCheck stop_check_;
  PointCloud2::ConstSharedPtr cloud_;
  Points lane_points_;
  bool start_requested_;
  bool stopped_ = false;

  std::thread thread_;
};
}  // namespace autoware::lidar_pose_initializer

#endif  // LIDAR_POSE_INITIALIZER_NODE_HPP_
