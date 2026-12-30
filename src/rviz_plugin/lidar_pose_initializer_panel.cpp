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

#include "lidar_pose_initializer_panel.hpp"

#include <QGridLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>

namespace autoware::lidar_pose_initializer
{
namespace
{
constexpr auto green = "#2e9e4f";
constexpr auto red = "#d64541";
constexpr auto gray = "#808080";
constexpr auto node_name = "/lidar_pose_initializer";
constexpr qint64 fresh_ms = 3000;          // older messages do not count
constexpr qint64 fresh_odometry_ms = 500;  // comes at a high rate
constexpr qint64 settled_ms = 1500;        // then the transforms to the map come regularly
constexpr double min_misfit = 0.05;  // below that it is noise, see min_unexplained of the node

void enable_clouds(rviz_common::DisplayGroup * group, const QString & topic, const bool on)
{
  for (int i = 0; i < group->numDisplays(); ++i) {
    auto * display = group->getDisplayAt(i);
    if (auto * inner = qobject_cast<rviz_common::DisplayGroup *>(display)) {
      enable_clouds(inner, topic, on);
    } else if (
      display->getClassId() == "rviz_default_plugins/PointCloud2" &&
      display->subProp("Topic")->getValue().toString() == topic) {
      display->setEnabled(on);
    }
  }
}

QString position_text(const double x, const double y)
{
  return QString("(%1, %2)").arg(x, 0, 'f', 2).arg(y, 0, 'f', 2);
}

QString heading_text(const double yaw)
{
  return QString("%1°").arg(yaw * 180.0 / M_PI, 0, 'f', 0);
}

QString difference_text(const double distance)
{
  return QString("  <span style='color:%1'><b>%2 m off</b></span>")
    .arg(distance < 0.5 ? green : red)
    .arg(distance, 0, 'f', 2);
}
}  // namespace

LidarPoseInitializerPanel::LidarPoseInitializerPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  auto * layout = new QGridLayout(this);
  const auto add_row = [&](const QString & name) {
    const int row = layout->rowCount();
    auto * title = new QLabel(name);
    auto * value = new QLabel("-");
    title->setAlignment(Qt::AlignTop);
    value->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(title, row, 0);
    layout->addWidget(value, row, 1, 1, 2);
    return value;
  };
  gnss_label_ = add_row("<b>GNSS (reference)</b>");
  found_label_ = add_row("<b>Lidar search</b>");
  match_label_ = add_row("Match");
  autoware_label_ = add_row("Autoware");
  status_label_ = new QLabel("Ready");
  status_label_->setWordWrap(true);
  button_ = new QPushButton("Search");
  button_->setMinimumHeight(36);
  const int last = layout->rowCount();
  layout->addWidget(status_label_, last, 0, 1, 2);
  layout->addWidget(button_, last, 2);
  layout->setColumnStretch(1, 1);
  layout->setRowStretch(last + 1, 1);
  connect(button_, &QPushButton::clicked, this, [this]() { on_button(); });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() { on_timer(); });
}

void LidarPoseInitializerPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  sub_state_ = node_->create_subscription<State>(
    "/localization/initialization_state", rclcpp::QoS(1).transient_local(),
    [this](const State::ConstSharedPtr msg) { state_ = msg->state; });
  // Many nodes write to this topic, and RViz is busy just when the pose arrives: a short queue
  // loses the result
  sub_diagnostics_ = node_->create_subscription<DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1000),
    [this](const DiagnosticArray::ConstSharedPtr msg) { on_diagnostics(*msg); });
  sub_odometry_ = node_->create_subscription<Odometry>(
    "/localization/kinematic_state", rclcpp::SensorDataQoS(),
    [this](const Odometry::ConstSharedPtr msg) { on_odometry(*msg); });
  subscribe_gnss();
  client_initialize_ = node_->create_client<Initialize>("/localization/initialize");
  client_start_ = node_->create_client<Trigger>(std::string(node_name) + "/start");
  client_parameters_ =
    node_->create_client<GetParameters>(std::string(node_name) + "/get_parameters");
  timer_->start(200);
}

void LidarPoseInitializerPanel::subscribe_gnss()
{
  sub_gnss_ = node_->create_subscription<PoseStamped>(
    gnss_topic_.toStdString(), rclcpp::SensorDataQoS(),
    [this](const PoseStamped::ConstSharedPtr msg) {
      gnss_ = QPointF(msg->pose.position.x, msg->pose.position.y);
      since_gnss_.start();
    });
}

void LidarPoseInitializerPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  float antenna_forward = 0.0F;
  if (config.mapGetFloat("Antenna Forward", &antenna_forward)) antenna_forward_ = antenna_forward;
  config.mapGetString("Live Cloud Topic", &cloud_topic_);
  const QString previous_topic = gnss_topic_;
  config.mapGetString("GNSS Topic", &gnss_topic_);
  if (node_ && gnss_topic_ != previous_topic) subscribe_gnss();
}

void LidarPoseInitializerPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Antenna Forward", antenna_forward_);
  config.mapSetValue("GNSS Topic", gnss_topic_);
  config.mapSetValue("Live Cloud Topic", cloud_topic_);
}

void LidarPoseInitializerPanel::on_odometry(const Odometry & msg)
{
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  autoware_pose_ = Pose2d{p.x, p.y, yaw};
  speed_ = msg.twist.twist.linear.x;
  since_odometry_.start();
}

void LidarPoseInitializerPanel::on_button()
{
  if (step_ != Step::Idle) return;
  if (!client_start_->service_is_ready()) return finish("The node is not running", false);
  if (!state_) return finish("No localization state from Autoware", false);
  // The node checks this too, but then Autoware would already have lost its pose
  if (is_localized() && std::abs(speed_) > 0.1) {
    return finish("The vehicle is moving, stop it first", false);
  }
  show_clouds(false);  // before the transforms stop
  ++search_id_;
  failed_attempts_ = 0;
  start_refusal_.clear();
  since_initialized_.invalidate();
  found_pose_.reset();
  gnss_at_result_.reset();
  match_label_->setText("-");
  button_->setEnabled(false);
  since_button_.start();
  request_max_attempts();

  if (*state_ != State::INITIALIZED) return enter(Step::Start, "Starting the search ...");
  if (!client_initialize_->service_is_ready()) return finish("Autoware does not answer", false);
  // AUTO without a pose asks for GNSS. With gnss_enabled false it ends without any pose.
  auto request = std::make_shared<Initialize::Request>();
  request->method = Initialize::Request::AUTO;
  client_initialize_->async_send_request(
    request, [](const rclcpp::Client<Initialize>::SharedFuture) {});
  enter(Step::Reset, "Resetting the old pose ...");
}

void LidarPoseInitializerPanel::request_max_attempts()
{
  if (!client_parameters_->service_is_ready()) return;
  auto request = std::make_shared<GetParameters::Request>();
  request->names = {"max_attempts"};
  client_parameters_->async_send_request(
    request, [this](const rclcpp::Client<GetParameters>::SharedFuture future) {
      const auto values = future.get()->values;
      if (!values.empty() && values.front().integer_value > 0) {
        max_attempts_ = static_cast<int>(values.front().integer_value);
      }
    });
}

void LidarPoseInitializerPanel::request_start()
{
  start_requested_ = true;
  client_start_->async_send_request(
    std::make_shared<Trigger::Request>(),
    [this, id = search_id_](const rclcpp::Client<Trigger>::SharedFuture future) {
      if (id != search_id_ || step_ != Step::Start) return;
      const auto response = future.get();
      if (response->success) return enter(Step::Search, "Searching ...");
      // E.g. the node has not heard of the new state yet: the timer asks again
      start_refusal_ = QString::fromStdString(response->message);
      start_requested_ = false;
    });
}

void LidarPoseInitializerPanel::enter(const Step step, const QString & text)
{
  step_ = step;
  start_requested_ = false;
  since_step_.start();
  status_label_->setStyleSheet("");
  status_label_->setText(text);
}

void LidarPoseInitializerPanel::finish(const QString & text, const bool is_success)
{
  step_ = Step::Idle;
  status_label_->setStyleSheet(
    QString("color: %1; font-weight: bold;").arg(is_success ? green : red));
  status_label_->setText(text);
  button_->setEnabled(true);
}

void LidarPoseInitializerPanel::on_timer()
{
  show_poses();
  update_clouds();
  if (step_ == Step::Reset) {
    if (*state_ == State::UNINITIALIZED) {
      enter(Step::Start, "Starting the search ...");
    } else if (since_step_.elapsed() > 15000) {
      finish("Autoware kept its old pose. Is gnss_enabled false?", false);
    }
  } else if (step_ == Step::Start) {
    if (!start_requested_) request_start();
    if (since_step_.elapsed() > 10000) {
      finish("The node did not start the search. " + start_refusal_, false);
    }
  } else if (step_ == Step::Search) {
    wait_for_result();
  }
}

void LidarPoseInitializerPanel::wait_for_result()
{
  status_label_->setText(QString("Searching ... %1 s (attempt %2/%3)")
                           .arg(since_button_.elapsed() / 1000)
                           .arg(std::min(failed_attempts_ + 1, max_attempts_))
                           .arg(max_attempts_));
  // If the result got lost on the way, but Autoware has a pose, do not keep the user waiting
  if (*state_ != State::INITIALIZED) {
    since_initialized_.invalidate();
  } else if (!since_initialized_.isValid()) {
    since_initialized_.start();
  } else if (since_initialized_.elapsed() > 2000 && is_localized()) {
    found_pose_ = autoware_pose_;
    is_found_pose_sent_ = true;
    if (has_gnss()) gnss_at_result_ = gnss_;
    return finish(QString("Pose found (%1 s)").arg(since_button_.elapsed() / 1000), true);
  }
  if (since_step_.elapsed() > 90000) finish("No result from the node", false);
}

void LidarPoseInitializerPanel::on_diagnostics(const DiagnosticArray & msg)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  for (const auto & status : msg.status) {
    if (status.name != "lidar_pose_initializer: search_status") continue;
    std::string message = status.message;
    std::map<std::string, double> values;
    for (const auto & item : status.values) {
      if (item.key == "result") {
        message = item.value;
      } else {
        values[item.key] = std::strtod(item.value.c_str(), nullptr);
      }
    }
    on_result(status.level != DiagnosticStatus::OK, message, values);
  }
}

void LidarPoseInitializerPanel::on_result(
  const bool is_failure, const std::string & message, const std::map<std::string, double> & values)
{
  // Idle: a search that somebody else started, such as the one when the node starts
  if (step_ != Step::Search && step_ != Step::Idle) return;
  const bool is_own = step_ == Step::Search;
  if (!is_failure && values.count("x") == 0) {
    if (is_own) finish("The pose was set by somebody else during the search", false);
    return;
  }

  found_pose_.reset();
  match_label_->setText("-");
  if (values.count("x") > 0) {
    found_pose_ = Pose2d{values.at("x"), values.at("y"), values.at("yaw")};
    is_found_pose_sent_ = !is_failure;
    gnss_at_result_.reset();
    if (has_gnss()) gnss_at_result_ = gnss_;
    auto text = QString("%1% overlap").arg(100.0 * values.at("overlap"), 0, 'f', 0);
    if (values.count("rival_misfit") > 0) {
      const double ratio = values.at("rival_misfit") / std::max(values.at("misfit"), min_misfit);
      text += QString(", %1 x better than the second best").arg(ratio, 0, 'f', 1);
    }
    match_label_->setText(text);
  }
  if (!is_failure) {
    finish(
      is_own ? QString("Pose found (%1 s)").arg(since_button_.elapsed() / 1000) : "Pose found",
      true);
  } else if (!is_own) {
    finish("An attempt failed: " + QString::fromStdString(message), false);
  } else if (++failed_attempts_ >= max_attempts_) {
    finish("No pose sent: " + QString::fromStdString(message), false);
  }
  show_poses();
}

bool LidarPoseInitializerPanel::is_localized() const
{
  return state_ && *state_ == State::INITIALIZED && autoware_pose_ &&
         since_odometry_.elapsed() < fresh_odometry_ms;
}

bool LidarPoseInitializerPanel::has_gnss() const
{
  return gnss_ && since_gnss_.elapsed() < fresh_ms;
}

void LidarPoseInitializerPanel::update_clouds()
{
  if (step_ != Step::Idle || !is_localized()) {
    since_localized_.invalidate();
    show_clouds(false);
  } else if (!since_localized_.isValid()) {
    since_localized_.start();
  } else if (since_localized_.elapsed() > settled_ms) {
    show_clouds(true);
  }
}

void LidarPoseInitializerPanel::show_clouds(const bool on)
{
  if (on == are_clouds_shown_ || cloud_topic_.isEmpty()) return;
  are_clouds_shown_ = on;
  enable_clouds(getDisplayContext()->getRootDisplayGroup(), cloud_topic_, on);
}

double LidarPoseInitializerPanel::distance_to_gnss(const QPointF & gnss, const Pose2d & pose) const
{
  return std::hypot(
    pose.x + antenna_forward_ * std::cos(pose.yaw) - gnss.x(),
    pose.y + antenna_forward_ * std::sin(pose.yaw) - gnss.y());
}

void LidarPoseInitializerPanel::show_poses()
{
  const bool is_standing =
    found_pose_ && gnss_at_result_ && gnss_ &&
    std::hypot(gnss_->x() - gnss_at_result_->x(), gnss_->y() - gnss_at_result_->y()) < 0.3;

  // GNSS knows only the antenna. For base_link the heading of somebody else is needed.
  if (!has_gnss()) {
    gnss_label_->setText("not received");
  } else if (is_localized() || (is_standing && is_found_pose_sent_)) {
    const double yaw = is_localized() ? autoware_pose_->yaw : found_pose_->yaw;
    gnss_label_->setText(position_text(
      gnss_->x() - antenna_forward_ * std::cos(yaw),
      gnss_->y() - antenna_forward_ * std::sin(yaw)));
  } else {
    gnss_label_->setText(position_text(gnss_->x(), gnss_->y()) + " (antenna)");
  }

  if (!found_pose_) {
    found_label_->setText("-");
  } else {
    QString text =
      position_text(found_pose_->x, found_pose_->y) + " " + heading_text(found_pose_->yaw);
    if (gnss_at_result_) text += difference_text(distance_to_gnss(*gnss_at_result_, *found_pose_));
    if (!is_found_pose_sent_) text += "<br>best candidate, not sent";
    if (gnss_at_result_ && has_gnss() && !is_standing) {
      text +=
        QString("<br><span style='color:%1'>the vehicle has moved since then</span>").arg(gray);
    }
    found_label_->setText(text);
  }

  if (!is_localized()) {
    autoware_label_->setText("no pose");
  } else {
    QString text =
      position_text(autoware_pose_->x, autoware_pose_->y) + " " + heading_text(autoware_pose_->yaw);
    if (has_gnss()) text += difference_text(distance_to_gnss(*gnss_, *autoware_pose_));
    autoware_label_->setText(text);
  }
}
}  // namespace autoware::lidar_pose_initializer

PLUGINLIB_EXPORT_CLASS(
  autoware::lidar_pose_initializer::LidarPoseInitializerPanel, rviz_common::Panel)
