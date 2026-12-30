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

#ifndef RVIZ_PLUGIN__LIDAR_POSE_INITIALIZER_PANEL_HPP_
#define RVIZ_PLUGIN__LIDAR_POSE_INITIALIZER_PANEL_HPP_

#include <QElapsedTimer>
#include <QLabel>
#include <QPointF>
#include <QPushButton>
#include <QTimer>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include <autoware_adapi_v1_msgs/msg/localization_initialization_state.hpp>
#include <autoware_localization_msgs/srv/initialize_localization.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <map>
#include <optional>
#include <string>

namespace autoware::lidar_pose_initializer
{
/**
 * @brief RViz panel with a button that searches the pose of the standing vehicle again.
 *
 * Autoware forgets its pose, the node searches the whole map, and the result is shown next to the
 * GNSS position. GNSS is only shown here, the node does not get it. RViz calls the subscriptions
 * and the timer in its GUI thread, so nothing in here may wait.
 */
class LidarPoseInitializerPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit LidarPoseInitializerPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
  using GetParameters = rcl_interfaces::srv::GetParameters;
  using Initialize = autoware_localization_msgs::srv::InitializeLocalization;
  using Odometry = nav_msgs::msg::Odometry;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using State = autoware_adapi_v1_msgs::msg::LocalizationInitializationState;
  using Trigger = std_srvs::srv::Trigger;

  enum class Step { Idle, Reset, Start, Search };
  struct Pose2d
  {
    double x;
    double y;
    double yaw;
  };

  void on_button();
  void on_timer();
  void on_diagnostics(const DiagnosticArray & msg);
  void on_result(
    bool is_failure, const std::string & message, const std::map<std::string, double> & values);
  void on_odometry(const Odometry & msg);
  void subscribe_gnss();
  void request_max_attempts();
  void request_start();
  void wait_for_result();
  void enter(Step step, const QString & text);
  void finish(const QString & text, bool is_success);
  void show_poses();
  void update_clouds();
  /// The live clouds are shown only while the vehicle is localized. Before that they wait in RViz
  /// for the first transform to the map, and tf2_ros of Humble can lock up RViz when it arrives:
  /// the thread of the transforms and the one of the messages each wait for a mutex of the other.
  void show_clouds(bool on);
  bool is_localized() const;
  bool has_gnss() const;
  /// Between the GNSS position and the antenna if base_link is at this pose
  double distance_to_gnss(const QPointF & gnss, const Pose2d & pose) const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<State>::SharedPtr sub_state_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr sub_diagnostics_;
  rclcpp::Subscription<PoseStamped>::SharedPtr sub_gnss_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_odometry_;
  rclcpp::Client<Initialize>::SharedPtr client_initialize_;
  rclcpp::Client<Trigger>::SharedPtr client_start_;
  rclcpp::Client<GetParameters>::SharedPtr client_parameters_;

  Step step_ = Step::Idle;
  int search_id_ = 0;  // answers to an older search are ignored
  int failed_attempts_ = 0;
  int max_attempts_ = 3;
  bool start_requested_ = false;
  QString start_refusal_;
  QElapsedTimer since_step_;
  QElapsedTimer since_button_;
  QElapsedTimer since_gnss_;
  QElapsedTimer since_odometry_;
  QElapsedTimer since_localized_;
  QElapsedTimer since_initialized_;  // while the result of the node is awaited

  std::optional<uint16_t> state_;
  std::optional<QPointF> gnss_;
  std::optional<QPointF> gnss_at_result_;
  std::optional<Pose2d> autoware_pose_;
  std::optional<Pose2d> found_pose_;
  double speed_ = 0.0;
  bool is_found_pose_sent_ = false;
  bool are_clouds_shown_ = true;  // unknown at first: the first timer call switches them off

  // Saved in the RViz config
  double antenna_forward_ = 0.0;  // [m] from base_link to the GNSS antenna
  QString gnss_topic_ = "/sensing/gnss/pose";
  QString cloud_topic_ = "/sensing/lidar/concatenated/pointcloud";  // empty: leave all displays

  QLabel * gnss_label_;
  QLabel * found_label_;
  QLabel * match_label_;
  QLabel * autoware_label_;
  QLabel * status_label_;
  QPushButton * button_;
  QTimer * timer_;
};
}  // namespace autoware::lidar_pose_initializer

#endif  // RVIZ_PLUGIN__LIDAR_POSE_INITIALIZER_PANEL_HPP_
