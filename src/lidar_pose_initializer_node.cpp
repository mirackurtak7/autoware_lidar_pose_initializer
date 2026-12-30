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

#include "lidar_pose_initializer_node.hpp"

#include "lane_points.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::lidar_pose_initializer
{
namespace
{
using diagnostic_msgs::msg::DiagnosticStatus;

/// This attempt failed, another one may succeed
struct SearchError : public std::runtime_error
{
  using std::runtime_error::runtime_error;
};

/// Somebody else, e.g. the operator in RViz, initialized the localization
struct AlreadyInitialized
{
};

/// The node is being destroyed
struct Stopped
{
};

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void append_points(const sensor_msgs::msg::PointCloud2 & cloud, Points & points)
{
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    const Eigen::Vector3d point = Eigen::Vector3f(*x, *y, *z).cast<double>();
    if (point.allFinite()) points.push_back(point);
  }
}
}  // namespace

LidarPoseInitializer::LidarPoseInitializer(const rclcpp::NodeOptions & options)
: rclcpp::Node("lidar_pose_initializer", options),
  map_frame_(declare_parameter<std::string>("map_frame")),
  base_frame_(declare_parameter<std::string>("base_frame")),
  search_radius_(declare_parameter<double>("search_radius")),
  lane_spacing_(declare_parameter<double>("lane_spacing")),
  level_height_(declare_parameter<double>("level_height")),
  near_ranges_{
    declare_parameter<double>("near.scan_range"), declare_parameter<double>("near.coarse_range")},
  far_ranges_{
    declare_parameter<double>("far.scan_range"), declare_parameter<double>("far.coarse_range")},
  near_directions_(declare_parameter<int>("near.min_directions")),
  near_height_(declare_parameter<double>("near.min_height")),
  near_points_(declare_parameter<int>("near.min_points")),
  selection_{
    declare_parameter<double>("min_overlap"), declare_parameter<double>("min_rival_ratio"),
    declare_parameter<double>("min_unexplained"), declare_parameter<double>("same_pose_distance"),
    declare_parameter<double>("same_pose_yaw")},
  inlier_distance_(declare_parameter<double>("inlier_distance")),
  inlier_spacing_ratio_(declare_parameter<double>("inlier_spacing_ratio")),
  inlier_distance_min_(declare_parameter<double>("inlier_distance_min")),
  keep_map_(declare_parameter<bool>("keep_map")),
  max_attempts_(declare_parameter<int>("max_attempts")),
  retry_interval_(declare_seconds("retry_interval")),
  pointcloud_timeout_(declare_seconds("pointcloud_timeout")),
  map_timeout_(declare_seconds("map_timeout")),
  initialize_timeout_(declare_seconds("initialize_timeout")),
  initialized_timeout_(declare_seconds("initialized_timeout")),
  other_initialization_timeout_(declare_seconds("other_initialization_timeout")),
  matching_(declare_matching_parameters()),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_, this, false),
  diagnostics_(this, "search_status"),
  stop_check_(
    {declare_parameter<bool>("stop_check.enabled"),
     declare_parameter<double>("stop_check.max_speed"),
     declare_parameter<double>("stop_check.duration"),
     declare_parameter<double>("stop_check.timeout")}),
  start_requested_(declare_parameter<bool>("search_at_start"))
{
  if (far_ranges_.scan < near_ranges_.scan || far_ranges_.coarse < near_ranges_.coarse) {
    throw std::invalid_argument("the far ranges must not be shorter than the near ones");
  }
  tf_buffer_.setUsingDedicatedThread(true);  // the search thread waits, the executor receives

  const auto latched = rclcpp::QoS(1).transient_local();
  sub_state_ = create_subscription<State>(
    "~/input/initialization_state", latched, [this](const State::ConstSharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex_);
      state_ = msg->state;
      changed_.notify_all();
    });
  sub_vector_map_ = create_subscription<LaneletMapBin>(
    "~/input/vector_map", latched,
    [this](const LaneletMapBin::ConstSharedPtr msg) { on_vector_map(msg); });
  sub_twist_ = create_subscription<TwistStamped>(
    "~/input/twist", rclcpp::SensorDataQoS(), [this](const TwistStamped::ConstSharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex_);
      stop_check_.add(steady_seconds(), msg->twist.twist.linear.x);
    });
  client_map_ = create_client<GetMap>("~/partial_map_load");
  client_initialize_ = create_client<Initialize>("~/initialize");
  service_start_ = create_service<Trigger>(
    "~/start",
    [this](const Trigger::Request::SharedPtr request, const Trigger::Response::SharedPtr response) {
      on_start(request, response);
    });
  thread_ = std::thread([this]() { run(); });
}

LidarPoseInitializer::~LidarPoseInitializer()
{
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
    changed_.notify_all();
  }
  thread_.join();
}

LidarPoseInitializer::Seconds LidarPoseInitializer::declare_seconds(const std::string & name)
{
  return Seconds(declare_parameter<double>(name));
}

MatchingParameters LidarPoseInitializer::declare_matching_parameters()
{
  MatchingParameters params{};
  const auto declare = [this](const std::string & name, auto & value) {
    using Value = std::decay_t<decltype(value)>;
    value = declare_parameter<Value>("matching." + name);
  };
  declare("threads", params.threads);
  declare("voxel", params.voxel);
  declare("floor_height", params.floor_height);
  declare("floor_cell", params.floor_cell);
  declare("object_range", params.object_range);
  declare("object_cell", params.object_cell);
  declare("object_length", params.object_length);
  declare("object_width", params.object_width);
  declare("object_height", params.object_height);
  declare("level_range", params.level_range);
  declare("level_distance", params.level_distance);
  declare("level_share", params.level_share);
  declare("level_tilt_min", params.level_tilt_min);
  declare("level_tilt_max", params.level_tilt_max);
  declare("fine_points", params.fine_points);
  declare("floor_points", params.floor_points);
  declare("min_scan_points", params.min_scan_points);
  declare("min_map_points", params.min_map_points);
  declare("spacing_samples", params.spacing_samples);
  declare("cell", params.cell);
  declare("yaw_step", params.yaw_step);
  declare("search_depth", params.search_depth);
  declare("height_steps", params.height_steps);
  declare("slope_range", params.slope_range);
  declare("slope_step", params.slope_step);
  declare("sigma", params.sigma);
  declare("blur_cells", params.blur_cells);
  declare("position_step", params.position_step);
  declare("block", params.block);
  declare("screening_points", params.screening_points);
  declare("screened_positions", params.screened_positions);
  declare("middle_points", params.middle_points);
  declare("middle_positions", params.middle_positions);
  declare("coarse_points", params.coarse_points);
  declare("kept_positions", params.kept_positions);
  declare("block_starts", params.block_starts);
  declare("viewpoint_height", params.viewpoint_height);
  declare("ray_range", params.ray_range);
  declare("ray_margin", params.ray_margin);
  declare("ray_weight", params.ray_weight);
  declare("icp_starts", params.icp_starts);
  declare("icp_starts_confirm", params.icp_starts_confirm);
  declare("start_fit", params.start_fit);
  declare("start_ray_weight", params.start_ray_weight);
  declare("start_distance", params.start_distance);
  declare("start_yaw", params.start_yaw);
  declare("icp_iterations", params.icp_iterations);
  declare("icp_gate_first", params.icp_gate_first);
  declare("icp_gate_last", params.icp_gate_last);
  declare("min_icp_points", params.min_icp_points);
  declare("plane_points", params.plane_points);
  declare("plane_neighbours", params.plane_neighbours);
  declare("plane_reach", params.plane_reach);
  declare("plane_iterations", params.plane_iterations);
  declare("plane_gate_first", params.plane_gate_first);
  declare("plane_gate_last", params.plane_gate_last);
  declare("plane_softness", params.plane_softness);
  declare("plane_max_move", params.plane_max_move);
  declare("nudge", params.nudge);
  declare("nudge_rounds", params.nudge_rounds);
  declare("rival_distance", params.rival_distance);
  declare("rival_yaw", params.rival_yaw);
  return params;
}

void LidarPoseInitializer::on_vector_map(const LaneletMapBin::ConstSharedPtr msg)
{
  const auto map = experimental::lanelet2_utils::from_autoware_map_msgs(*msg);
  Points points = lane_points(*map, lane_spacing_, level_height_);
  if (points.empty()) RCLCPP_ERROR(get_logger(), "The vector map has no lanes to search.");
  const std::lock_guard<std::mutex> lock(mutex_);
  lane_points_ = std::move(points);
  changed_.notify_all();
}

void LidarPoseInitializer::on_start(
  const Trigger::Request::SharedPtr, const Trigger::Response::SharedPtr response)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  response->success = state_ != State::INITIALIZED;
  if (!response->success) {
    response->message = "localization is already initialized";
    return;
  }
  if (stop_state() == StopCheck::State::Moving) {
    response->success = false;
    response->message = "the vehicle is moving";
    return;
  }
  response->message = "search requested";
  start_requested_ = true;
  changed_.notify_all();
}

void LidarPoseInitializer::run()
{
  try {
    while (true) {
      while (!wait_for(Seconds(1.0), [this]() { return start_requested_; })) {
      }
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        start_requested_ = false;
      }
      search_with_retries();
      // Until the next search: receive nothing large and give the memory back
      receive_clouds(false);
      if (!keep_map_) map_.reset();
      RCLCPP_INFO(get_logger(), "Resting until ~/start is called.");
    }
  } catch (const Stopped &) {
    receive_clouds(false);
  }
}

bool LidarPoseInitializer::wait_for(const Seconds timeout, const std::function<bool()> & condition)
{
  std::unique_lock<std::mutex> lock(mutex_);
  const bool fulfilled =
    changed_.wait_for(lock, timeout, [&]() { return stopped_ || condition(); });
  if (stopped_ || !rclcpp::ok()) throw Stopped();
  return fulfilled;
}

void LidarPoseInitializer::search_with_retries()
{
  for (int attempt = 1; attempt <= max_attempts_; ++attempt) {
    matches_.clear();
    try {
      wait_until_ready();
      search_everywhere(attempt);
      const std::string message = "initialized at " + to_string(matches_.front().pose);
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
      report(DiagnosticStatus::OK, message, attempt);
      return;
    } catch (const AlreadyInitialized &) {
      RCLCPP_INFO(get_logger(), "Localization was initialized elsewhere, not interfering.");
      report(DiagnosticStatus::OK, "already initialized", attempt);
      return;
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Attempt %d/%d failed: %s", attempt, max_attempts_, e.what());
      report(DiagnosticStatus::WARN, e.what(), attempt);
    }
    if (attempt < max_attempts_) wait_for(retry_interval_, []() { return false; });
  }
  RCLCPP_ERROR(
    get_logger(),
    "Could not find the vehicle on the map. Initialize manually or call ~/start to search again.");
}

void LidarPoseInitializer::search_everywhere(const int attempt)
{
  if (inlier_distance_ <= 0.0) {
    // With a point spacing of 0.22 m, 0.1 m rejected correct poses. In dense maps the lidar noise
    // and the error of the pose set the minimum.
    inlier_distance_ = std::max(inlier_distance_min_, inlier_spacing_ratio_ * map_->spacing());
    RCLCPP_INFO(get_logger(), "Inlier distance for this map: %.2f m", inlier_distance_);
  }
  const Points scan = get_scan();
  // On wide and open roads too little is near. Elsewhere the near ranges are faster, and the far
  // ones get every second attempt.
  const int directions =
    directions_with_structure(scan, near_ranges_.coarse, near_height_, near_points_, matching_);
  const bool is_far = directions < near_directions_ || attempt % 2 == 0;
  const Ranges & ranges = is_far ? far_ranges_ : near_ranges_;
  RCLCPP_INFO(
    get_logger(),
    "Searching all lanes. Structures near the vehicle in %d of 36 directions: using "
    "the scan up to %.0f m",
    directions, ranges.scan);

  matches_ = match(*map_, scan, matching_.icp_starts, ranges);
  const std::string doubt = reason_for_doubt(matches_, selection_);
  if (!doubt.empty()) throw SearchError(doubt);

  // Search around the winner with a new scan: the vehicle must not have moved
  const Pose found = matches_.front().pose;
  const auto map_around = load_map({found.translation});
  const Match check = match(*map_around, get_scan(), matching_.icp_starts_confirm, ranges).front();
  if (check.overlap < selection_.min_overlap || !is_same_pose(found, check.pose, selection_)) {
    throw SearchError(to_string(found) + " was not confirmed by the second scan");
  }
  initialize(check.pose);
}

void LidarPoseInitializer::wait_until_ready()
{
  receive_clouds(true);
  while (true) {
    check_not_initialized();
    std::string missing;
    const auto need = [&missing](const bool is_there, const std::string & name) {
      if (!is_there) missing += (missing.empty() ? "" : ", ") + name;
      return is_there;
    };
    Points lanes;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      need(state_ != State::UNKNOWN, "initialization state");
      if (need(stop_state() != StopCheck::State::Unknown, "vehicle velocity")) {
        need(stop_state() == StopCheck::State::Stopped, "the vehicle to stop");
      }
      lanes = lane_points_;
    }
    const bool can_load = need(!lanes.empty(), "vector map") &&
                          need(client_map_->service_is_ready(), "partial map service");
    if (can_load && !map_) {
      map_ = load_map(lanes);  // use the time while the lidar starts
      continue;
    }
    need(cloud_is_fresh(), "point cloud");
    need(client_initialize_->service_is_ready(), "initialize service");
    if (missing.empty()) return;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for: %s", missing.c_str());
    wait_for(Seconds(0.5), []() { return false; });
  }
}

void LidarPoseInitializer::receive_clouds(const bool on)
{
  // Full clouds are expensive to receive
  if (on && !sub_cloud_) {
    sub_cloud_ = create_subscription<PointCloud2>(
      "~/input/pointcloud", rclcpp::SensorDataQoS(), [this](const PointCloud2::ConstSharedPtr msg) {
        const std::lock_guard<std::mutex> lock(mutex_);
        cloud_ = msg;
        changed_.notify_all();
      });
  } else if (!on) {
    sub_cloud_.reset();
    const std::lock_guard<std::mutex> lock(mutex_);
    cloud_.reset();
  }
}

void LidarPoseInitializer::check_not_initialized()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || !rclcpp::ok()) throw Stopped();
  if (state_ == State::INITIALIZED) throw AlreadyInitialized();
}

void LidarPoseInitializer::check_search_allowed()
{
  check_not_initialized();
  const std::lock_guard<std::mutex> lock(mutex_);
  // Without a velocity the second scan still tells a movement
  if (stop_state() == StopCheck::State::Moving) throw SearchError("the vehicle moved");
}

StopCheck::State LidarPoseInitializer::stop_state() const
{
  return stop_check_.state(steady_seconds());
}

bool LidarPoseInitializer::cloud_is_fresh()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return cloud_ && (now() - cloud_->header.stamp).seconds() <= pointcloud_timeout_.count();
}

Points LidarPoseInitializer::get_scan()
{
  receive_clouds(true);
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    cloud_.reset();
  }
  PointCloud2::ConstSharedPtr cloud;
  const bool received = wait_for(pointcloud_timeout_, [&]() {
    cloud = cloud_;
    return cloud != nullptr;
  });
  receive_clouds(false);
  if (!received) throw SearchError("the point cloud stopped");

  Points points;
  append_points(*cloud, points);
  if (cloud->header.frame_id == base_frame_) return points;
  const auto transform = tf_buffer_.lookupTransform(  // throws a std::runtime_error
    base_frame_, cloud->header.frame_id, tf2::TimePointZero,
    std::chrono::duration_cast<tf2::Duration>(pointcloud_timeout_));
  const Eigen::Isometry3d to_base = tf2::transformToEigen(transform);
  for (auto & point : points) point = to_base * point;
  return points;
}

std::unique_ptr<SearchMap> LidarPoseInitializer::load_map(const Points & centers)
{
  Eigen::Vector3d low = centers.front();
  Eigen::Vector3d high = low;
  for (const auto & center : centers) {
    low = low.cwiseMin(center);
    high = high.cwiseMax(center);
  }
  const Eigen::Vector3d middle = (low + high) / 2.0;
  const auto request = std::make_shared<GetMap::Request>();
  request->area.center_x = static_cast<float>(middle.x());
  request->area.center_y = static_cast<float>(middle.y());
  request->area.radius =
    static_cast<float>((high - middle).head<2>().norm() + search_radius_ + far_ranges_.scan);
  const auto response = call<GetMap>(*client_map_, request, map_timeout_);
  Points points;
  for (const auto & cell : response->new_pointcloud_with_ids)
    append_points(cell.pointcloud, points);
  return std::make_unique<SearchMap>(points, centers, search_radius_, far_ranges_, matching_);
}

std::vector<Match> LidarPoseInitializer::match(
  const SearchMap & map, const Points & scan, const int starts, const Ranges & ranges)
{
  const auto matches =
    map.search(scan, ranges, inlier_distance_, starts, [this]() { check_search_allowed(); });
  for (const auto & match : matches) {
    RCLCPP_INFO(
      get_logger(), "%s %s: overlap %.2f, misfit %.2f",
      &match == &matches.front() ? "Best pose" : "Rival", to_string(match.pose).c_str(),
      match.overlap, match.misfit());
  }
  return matches;
}

void LidarPoseInitializer::initialize(const Pose & pose)
{
  // A running initialization, e.g. from RViz, goes first
  if (!wait_for(
        other_initialization_timeout_, [this]() { return state_ != State::INITIALIZING; })) {
    throw SearchError("another initialization is still running");
  }
  check_search_allowed();

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = pose.rotation;
  transform.translation() = pose.translation;
  const auto request = std::make_shared<Initialize::Request>();
  request->method = Initialize::Request::DIRECT;
  request->pose_with_covariance.resize(1);
  request->pose_with_covariance[0].header.frame_id = map_frame_;
  request->pose_with_covariance[0].header.stamp = now();
  request->pose_with_covariance[0].pose.pose = tf2::toMsg(transform);
  const auto response = call<Initialize>(*client_initialize_, request, initialize_timeout_);
  if (!response->status.success) {
    throw SearchError("initialize was rejected: " + response->status.message);
  }
  // The service succeeds even if the EKF or the NDT did not start. The state tells the truth.
  if (!wait_for(initialized_timeout_, [this]() { return state_ == State::INITIALIZED; })) {
    throw SearchError("localization did not become initialized");
  }
}

template <class Service>
typename Service::Response::SharedPtr LidarPoseInitializer::call(
  rclcpp::Client<Service> & client, const typename Service::Request::SharedPtr request,
  const Seconds timeout)
{
  auto future = client.async_send_request(request);
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
    if (std::chrono::steady_clock::now() > end) {
      client.remove_pending_request(future);
      throw SearchError(std::string(client.get_service_name()) + " did not answer");
    }
    wait_for(Seconds(0.0), []() { return true; });  // throws when the node is stopped
  }
  return future.get();
}

void LidarPoseInitializer::report(
  const int8_t level, const std::string & message, const int attempt)
{
  diagnostics_.clear();
  diagnostics_.add_key_value("result", message);  // the message itself is only kept for a failure
  diagnostics_.add_key_value("attempt", attempt);
  if (!matches_.empty()) {
    const auto & best = matches_.front();
    diagnostics_.add_key_value("x", best.pose.translation.x());
    diagnostics_.add_key_value("y", best.pose.translation.y());
    diagnostics_.add_key_value(
      "yaw", std::atan2(best.pose.rotation(1, 0), best.pose.rotation(0, 0)));
    diagnostics_.add_key_value("overlap", best.overlap);
    diagnostics_.add_key_value("misfit", best.misfit());
  }
  if (matches_.size() > 1) diagnostics_.add_key_value("rival_misfit", matches_[1].misfit());
  diagnostics_.update_level_and_message(level, message);
  diagnostics_.publish(now());
}
}  // namespace autoware::lidar_pose_initializer

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::lidar_pose_initializer::LidarPoseInitializer)
