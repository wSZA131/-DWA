// Copyright 2026. Course project: rule-based adaptive DWA for Nav2.

#include "adaptive_dwa_controller/adaptive_dwa_controller.hpp"

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace adaptive_dwa
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

/// CPU time consumed by the calling thread / by the whole process, in seconds.
/// clock_gettime is used instead of getrusage because the latter is quantised
/// to the scheduler tick and returns 0 for sub-millisecond cycles.
double cpuSeconds(clockid_t clock_id)
{
  struct timespec now
  {
  };
  if (clock_gettime(clock_id, &now) != 0) {
    return 0.0;
  }
  return static_cast<double>(now.tv_sec) + 1e-9 * now.tv_nsec;
}

double threadCpuSeconds()
{
  return cpuSeconds(CLOCK_THREAD_CPUTIME_ID);
}

double processCpuSeconds()
{
  return cpuSeconds(CLOCK_PROCESS_CPUTIME_ID);
}

double normalizeAngle(double angle)
{
  while (angle > kPi) {angle -= 2.0 * kPi;}
  while (angle < -kPi) {angle += 2.0 * kPi;}
  return angle;
}

double distance2D(const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::Pose & b)
{
  return std::hypot(
    a.pose.position.x - b.position.x,
    a.pose.position.y - b.position.y);
}

/// Min-max normalisation over the admissible set, as in DWA-style critics.
///
/// ``min_span`` is a dead-band: when the best and the worst candidate differ by
/// less than that, the critic cannot discriminate and contributes a neutral
/// 0.5 instead of amplifying measurement noise into a full 0..1 swing. Without
/// it, a corridor where every rollout sees almost the same clearance makes the
/// clearance critic dominate on noise alone (the robot then hesitates and
/// grazes the walls).
double normalizeValue(double value, double lower, double upper, double min_span = 1e-6)
{
  const double span = upper - lower;
  if (span < std::max(min_span, 1e-6)) {
    return 0.5;
  }
  return clampValue((value - lower) / span, 0.0, 1.0);
}
}  // namespace

void AdaptiveDwaController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("AdaptiveDwaController: unable to lock the parent node");
  }

  logger_ = node->get_logger();
  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();
  robot_frame_ = costmap_ros_->getBaseFrameID();

  // ---------------- adaptation parameters ----------------
  config_.horizon_nominal = declareOrGet<double>("horizon_nominal", config_.horizon_nominal);
  config_.horizon_min = declareOrGet<double>("horizon_min", config_.horizon_min);
  config_.horizon_max = declareOrGet<double>("horizon_max", config_.horizon_max);
  config_.horizon_free_gain = declareOrGet<double>("k_free", config_.horizon_free_gain);
  config_.horizon_risk_gain = declareOrGet<double>("k_risk", config_.horizon_risk_gain);
  config_.weight_base = declareOrGet<double>("obstacle_weight_base", config_.weight_base);
  config_.weight_risk_gain = declareOrGet<double>("k_weight", config_.weight_risk_gain);
  config_.risk_distance_gain = declareOrGet<double>("risk_distance_gain", config_.risk_distance_gain);
  config_.risk_closing_gain = declareOrGet<double>("risk_closing_gain", config_.risk_closing_gain);
  config_.risk_reference = declareOrGet<double>("risk_reference", config_.risk_reference);
  config_.risk_safe_distance =
    declareOrGet<double>("risk_safe_distance", config_.risk_safe_distance);
  config_.risk_distance_eps = declareOrGet<double>("risk_distance_eps", config_.risk_distance_eps);
  config_.closing_filter_alpha =
    declareOrGet<double>("closing_filter_alpha", config_.closing_filter_alpha);
  config_.closing_saturation = declareOrGet<double>("closing_saturation", config_.closing_saturation);
  config_.ego_motion_compensation =
    declareOrGet<bool>("ego_motion_compensation", config_.ego_motion_compensation);
  config_.risk_bearing_gate =
    declareOrGet<double>("risk_bearing_gate", config_.risk_bearing_gate);
  config_.threat_percentile =
    declareOrGet<double>("threat_percentile", config_.threat_percentile);
  config_.free_space_threshold =
    declareOrGet<double>("free_space_threshold", config_.free_space_threshold);
  config_.scan_range_max = declareOrGet<double>("scan_range_max", config_.scan_range_max);
  const double fov_deg = declareOrGet<double>("fov_deg", 180.0);
  config_.fov_half_angle = fov_deg * kPi / 360.0;

  // ---------------- kinematic parameters ----------------
  max_vel_x_ = declareOrGet<double>("max_vel_x", max_vel_x_);
  min_vel_x_ = declareOrGet<double>("min_vel_x", min_vel_x_);
  max_vel_theta_ = declareOrGet<double>("max_vel_theta", max_vel_theta_);
  acc_lim_x_ = declareOrGet<double>("acc_lim_x", acc_lim_x_);
  acc_lim_theta_ = declareOrGet<double>("acc_lim_theta", acc_lim_theta_);
  vx_samples_ = declareOrGet<int>("vx_samples", vx_samples_);
  vth_samples_ = declareOrGet<int>("vth_samples", vth_samples_);
  sim_time_step_ = declareOrGet<double>("sim_time_step", sim_time_step_);
  control_period_ = declareOrGet<double>("control_period", control_period_);
  lookahead_dist_ = declareOrGet<double>("lookahead_dist", lookahead_dist_);
  heading_weight_ = declareOrGet<double>("heading_weight", heading_weight_);
  progress_weight_ = declareOrGet<double>("progress_weight", progress_weight_);
  risk_gate_enabled_ = declareOrGet<bool>("risk_gate_enabled", risk_gate_enabled_);
  risk_gate_threshold_ = declareOrGet<double>("risk_gate_threshold", risk_gate_threshold_);
  velocity_weight_ = declareOrGet<double>("velocity_weight", velocity_weight_);
  clearance_cap_ = declareOrGet<double>("clearance_cap", clearance_cap_);
  clearance_horizon_ = declareOrGet<double>("clearance_horizon", clearance_horizon_);
  clearance_min_span_ = declareOrGet<double>("clearance_min_span", clearance_min_span_);
  collision_margin_ = declareOrGet<double>("collision_margin", collision_margin_);
  treat_unknown_as_obstacle_ =
    declareOrGet<bool>("treat_unknown_as_obstacle", treat_unknown_as_obstacle_);
  safety_stop_constraint_ =
    declareOrGet<bool>("safety_stop_constraint", safety_stop_constraint_);
  closing_aware_stop_ = declareOrGet<bool>("closing_aware_stop", closing_aware_stop_);
  closing_stop_margin_ = declareOrGet<double>("closing_stop_margin", closing_stop_margin_);
  standoff_gap_ = declareOrGet<double>("standoff_gap", standoff_gap_);
  weight_law_ = declareOrGet<std::string>("weight_law", weight_law_);
  weight_scale_gain_ = declareOrGet<double>("weight_scale_gain", weight_scale_gain_);
  publish_trajectories_ = declareOrGet<bool>("publish_trajectories", publish_trajectories_);
  publish_metrics_ = declareOrGet<bool>("publish_metrics", publish_metrics_);
  max_scan_age_ = declareOrGet<double>("max_scan_age", max_scan_age_);
  scan_topic_ = declareOrGet<std::string>("scan_topic", scan_topic_);
  trajectory_topic_ = declareOrGet<std::string>("trajectory_topic", trajectory_topic_);
  metrics_topic_ = declareOrGet<std::string>("metrics_topic", metrics_topic_);
  optimal_path_topic_ = declareOrGet<std::string>("optimal_path_topic", optimal_path_topic_);
  command_accel_limit_ = declareOrGet<bool>("command_accel_limit", command_accel_limit_);
  horizon_adaptation_enabled_ =
    declareOrGet<bool>("enable_horizon_adaptation", horizon_adaptation_enabled_);
  weight_adaptation_enabled_ =
    declareOrGet<bool>("enable_weight_adaptation", weight_adaptation_enabled_);

  config_.max_linear_speed = max_vel_x_;
  config_.braking_accel = acc_lim_x_;
  config_.control_period = control_period_;
  risk_estimator_.configure(config_);

  // ---------------- ROS interfaces ----------------
  auto scan_qos = rclcpp::SensorDataQoS();
  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, scan_qos,
    std::bind(&AdaptiveDwaController::scanCallback, this, std::placeholders::_1));

  traj_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    trajectory_topic_, rclcpp::QoS(1));
  metrics_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
    metrics_topic_, rclcpp::QoS(10));
  optimal_path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
    optimal_path_topic_, rclcpp::QoS(1));

  // Runtime ablation switches (no restart needed): each service flips one of the
  // two adaptive laws, which turns the plugin into the corresponding baseline.
  horizon_service_ = node->create_service<std_srvs::srv::SetBool>(
    "enable_horizon_adaptation",
    [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
      setHorizonAdaptation(request->data);
      response->success = true;
      response->message = request->data ? "horizon adaptation enabled" :
        "horizon adaptation disabled (fixed T0)";
    });
  weight_service_ = node->create_service<std_srvs::srv::SetBool>(
    "enable_weight_adaptation",
    [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
      setWeightAdaptation(request->data);
      response->success = true;
      response->message = request->data ? "obstacle weight adaptation enabled" :
        "obstacle weight adaptation disabled (fixed w0)";
    });

  RCLCPP_INFO(
    logger_,
    "[%s] adaptive DWA configured: T0=%.2fs T_min=%.2fs T_max=%.2fs w0=%.2f "
    "k1=%.2f k2=%.2f k3=%.2f d_free=%.2fm",
    plugin_name_.c_str(), config_.horizon_nominal, config_.horizon_min, config_.horizon_max,
    config_.weight_base, config_.horizon_free_gain, config_.horizon_risk_gain,
    config_.weight_risk_gain, config_.free_space_threshold);
}

template<typename T>
T AdaptiveDwaController::declareOrGet(const std::string & key, const T & default_value)
{
  auto node = node_.lock();
  const std::string full_key = plugin_name_ + "." + key;
  nav2_util::declare_parameter_if_not_declared(
    node, full_key, rclcpp::ParameterValue(default_value));
  T value{default_value};
  if (!node->get_parameter(full_key, value)) {
    RCLCPP_WARN(logger_, "Parameter '%s' not available, using default", full_key.c_str());
  }
  return value;
}

void AdaptiveDwaController::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up controller: %s", plugin_name_.c_str());
  scan_sub_.reset();
  traj_pub_.reset();
  metrics_pub_.reset();
  optimal_path_pub_.reset();
  horizon_service_.reset();
  weight_service_.reset();
  distance_field_.clear();
  candidates_.clear();
  path_.poses.clear();
}

void AdaptiveDwaController::activate()
{
  RCLCPP_INFO(logger_, "Activating controller: %s", plugin_name_.c_str());
  if (traj_pub_) {
    traj_pub_->on_activate();
  }
  if (metrics_pub_) {
    metrics_pub_->on_activate();
  }
  if (optimal_path_pub_) {
    optimal_path_pub_->on_activate();
  }
  risk_estimator_.reset();
  last_cycle_time_ = 0.0;
}

void AdaptiveDwaController::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating controller: %s", plugin_name_.c_str());
  if (traj_pub_) {
    traj_pub_->on_deactivate();
  }
  if (metrics_pub_) {
    metrics_pub_->on_deactivate();
  }
  if (optimal_path_pub_) {
    optimal_path_pub_->on_deactivate();
  }
}

void AdaptiveDwaController::setPlan(const nav_msgs::msg::Path & path)
{
  path_ = path;
  local_goal_valid_ = false;
  risk_estimator_.reset();
  last_cycle_time_ = 0.0;
  if (!path_.poses.empty()) {
    RCLCPP_DEBUG(
      logger_, "[FollowPath] received plan: frame='%s' poses=%zu first=(%.2f, %.2f)",
      path_.header.frame_id.c_str(), path_.poses.size(),
      path_.poses.front().pose.position.x, path_.poses.front().pose.position.y);
  }
}

void AdaptiveDwaController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit < 0.0) {
    speed_limit_scale_ = 1.0;
    return;
  }
  if (percentage) {
    speed_limit_scale_ = clampValue(speed_limit / 100.0, 0.0, 1.0);
  } else {
    speed_limit_scale_ = clampValue(speed_limit / std::max(max_vel_x_, 1e-3), 0.0, 1.0);
  }
}

void AdaptiveDwaController::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_scan_ = msg;
}

bool AdaptiveDwaController::updateLocalGoal(const geometry_msgs::msg::PoseStamped & pose)
{
  if (path_.poses.empty() || !tf_) {
    local_goal_valid_ = false;
    return false;
  }

  // Nav2 hands the global plan to the controller in the *global* frame (map)
  // while the robot pose arrives in the local costmap frame (odom). Both have
  // to be expressed in the same frame before any bearing is computed,
  // otherwise the heading critic is biased by the map->odom rotation and the
  // robot turns in circles.
  const std::string plan_frame = path_.header.frame_id.empty() ?
    costmap_ros_->getGlobalFrameID() : path_.header.frame_id;
  const std::string costmap_frame = costmap_ros_->getGlobalFrameID();

  geometry_msgs::msg::PoseStamped robot = pose;
  if (robot.header.frame_id != plan_frame) {
    try {
      // "latest available" instead of the message stamp: the pose timestamp is
      // *now*, and requiring an exact-time sample makes the lookup fail on a
      // single missed TF tick, which used to leave the robot standing still.
      // A zero stamp means "latest available": requiring an exact-time sample
      // makes the lookup fail on a single missed TF tick, which used to leave
      // the robot standing still for the whole episode.
      geometry_msgs::msg::PoseStamped query = pose;
      query.header.stamp = rclcpp::Time();
      robot = tf_->transform(query, plan_frame, tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException & ex) {
      auto node = node_.lock();
      if (node) {
        RCLCPP_WARN_THROTTLE(
          logger_, *node->get_clock(), 2000,
          "Cannot transform the robot pose into the plan frame '%s': %s",
          plan_frame.c_str(), ex.what());
      }
      local_goal_valid_ = false;
      return false;
    }
  }

  size_t closest = 0;
  double best_distance = std::numeric_limits<double>::max();
  for (size_t i = 0; i < path_.poses.size(); ++i) {
    const double dx = robot.pose.position.x - path_.poses[i].pose.position.x;
    const double dy = robot.pose.position.y - path_.poses[i].pose.position.y;
    const double d = std::hypot(dx, dy);
    if (d < best_distance) {
      best_distance = d;
      closest = i;
    }
  }

  // The look-ahead has to grow with the prediction horizon, otherwise the
  // rollout overshoots the local goal and the progress critic rewards slowing
  // down exactly when T_t grows.
  effective_lookahead_ = std::max(
    lookahead_dist_, max_vel_x_ * speed_limit_scale_ * adaptation_.horizon);
  const double lookahead = effective_lookahead_;

  size_t target = path_.poses.size() - 1;
  for (size_t i = closest; i < path_.poses.size(); ++i) {
    const double dx = robot.pose.position.x - path_.poses[i].pose.position.x;
    const double dy = robot.pose.position.y - path_.poses[i].pose.position.y;
    if (std::hypot(dx, dy) >= lookahead) {
      target = i;
      break;
    }
  }

  geometry_msgs::msg::PoseStamped goal = path_.poses[target];
  goal.header.frame_id = plan_frame;
  if (plan_frame != costmap_frame) {
    try {
      geometry_msgs::msg::PoseStamped goal_query = goal;
      goal_query.header.stamp = rclcpp::Time();
      goal = tf_->transform(goal_query, costmap_frame, tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException & ex) {
      auto node = node_.lock();
      if (node) {
        RCLCPP_WARN_THROTTLE(
          logger_, *node->get_clock(), 2000,
          "Cannot transform the local goal into the costmap frame '%s': %s",
          costmap_frame.c_str(), ex.what());
      }
      local_goal_valid_ = false;
      return false;
    }
  }

  local_goal_ = goal;
  local_goal_valid_ =
    std::isfinite(local_goal_.pose.position.x) && std::isfinite(local_goal_.pose.position.y);
  return local_goal_valid_;
}

void AdaptiveDwaController::buildDistanceField()
{
  costmap_ = costmap_ros_->getCostmap();
  const unsigned int size_x = costmap_->getSizeInCellsX();
  const unsigned int size_y = costmap_->getSizeInCellsY();
  if (size_x == 0 || size_y == 0) {
    distance_field_.clear();
    return;
  }

  std::vector<uint8_t> occupancy(static_cast<size_t>(size_x) * size_y, 0U);
  for (unsigned int my = 0; my < size_y; ++my) {
    for (unsigned int mx = 0; mx < size_x; ++mx) {
      const unsigned char cost = costmap_->getCost(mx, my);
      bool blocked = cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      if (treat_unknown_as_obstacle_ && cost == nav2_costmap_2d::NO_INFORMATION) {
        blocked = true;
      }
      occupancy[static_cast<size_t>(my) * size_x + mx] = blocked ? 1U : 0U;
    }
  }

  distance_field_.build(
    occupancy, static_cast<int>(size_x), static_cast<int>(size_y),
    costmap_->getResolution(), costmap_->getOriginX(), costmap_->getOriginY());
}

void AdaptiveDwaController::sampleDynamicWindow(double v_curr, double w_curr)
{
  candidates_.clear();

  const double dt = control_period_;
  // Safety envelope: when the normalised dynamic risk is very high (an obstacle
  // is about to sweep into the robot) the admissible speed is throttled down
  // continuously, reaching zero at R = 1. This is what makes the pure
  // "distance + closing rate" indicator able to brake for a crossing obstacle.
  double speed_upper = max_vel_x_ * speed_limit_scale_;
  if (risk_gate_enabled_ && adaptation_.dynamic_risk > risk_gate_threshold_) {
    const double scale =
      (1.0 - adaptation_.dynamic_risk) / std::max(1.0 - risk_gate_threshold_, 1e-3);
    speed_upper *= clampValue(scale, 0.0, 1.0);
  }
  double v_low = std::max(std::min(min_vel_x_, speed_upper), v_curr - acc_lim_x_ * dt);
  double v_high = std::min(speed_upper, v_curr + acc_lim_x_ * dt);
  double w_low = std::max(-max_vel_theta_, w_curr - acc_lim_theta_ * dt);
  double w_high = std::min(max_vel_theta_, w_curr + acc_lim_theta_ * dt);

  if (v_high < v_low) {std::swap(v_low, v_high);}
  if (w_high < w_low) {std::swap(w_low, w_high);}

  const int nv = std::max(3, vx_samples_);
  const int nw = std::max(3, vth_samples_);
  candidates_.reserve(static_cast<size_t>(nv * nw) + 1);

  for (int i = 0; i < nv; ++i) {
    const double v = v_low + (v_high - v_low) * static_cast<double>(i) /
      static_cast<double>(nv - 1);
    for (int j = 0; j < nw; ++j) {
      const double w = w_low + (w_high - w_low) * static_cast<double>(j) /
        static_cast<double>(nw - 1);
      Candidate candidate;
      candidate.v = v;
      candidate.w = w;
      candidates_.push_back(std::move(candidate));
    }
  }

  // Always offer a hard stop, which keeps the controller safe in dead ends.
  Candidate stop;
  stop.v = 0.0;
  stop.w = 0.0;
  candidates_.push_back(stop);
}

void AdaptiveDwaController::simulate(const geometry_msgs::msg::PoseStamped & pose)
{
  const double horizon = std::max(adaptation_.horizon, sim_time_step_);
  const int steps = std::max(1, static_cast<int>(std::round(horizon / sim_time_step_)));
  const double dt = horizon / static_cast<double>(steps);

  const double yaw0 = tf2::getYaw(pose.pose.orientation);
  const double cx = pose.pose.position.x;
  const double cy = pose.pose.position.y;
  const double cyaw = std::cos(yaw0);
  const double syaw = std::sin(yaw0);
  const double brake_decel = std::max(acc_lim_x_, 1e-3);

  for (auto & candidate : candidates_) {
    const double v = candidate.v;
    const double w = candidate.w;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double min_clearance = std::numeric_limits<double>::max();
    // Clearance used by the *score* is evaluated over a fixed arc length so
    // that a longer prediction horizon does not systematically lower the score
    // (which would make the robot slower just because T_t grew).
    double min_clearance_near = std::numeric_limits<double>::max();
    double travelled = 0.0;
    double previous_x = 0.0;
    double previous_y = 0.0;
    bool feasible = true;

    candidate.points.clear();
    candidate.points.reserve(static_cast<size_t>(steps));

    for (int k = 0; k < steps; ++k) {
      if (std::fabs(w) < 1e-4) {
        x += v * dt * std::cos(theta);
        y += v * dt * std::sin(theta);
      } else {
        const double next_theta = theta + w * dt;
        x += v / w * (std::sin(next_theta) - std::sin(theta));
        y -= v / w * (std::cos(next_theta) - std::cos(theta));
        theta = next_theta;
      }

      const double wx = cx + cyaw * x - syaw * y;
      const double wy = cy + syaw * x + cyaw * y;

      geometry_msgs::msg::Point point;
      point.x = wx;
      point.y = wy;
      point.z = 0.03;
      candidate.points.push_back(point);

      const double clearance = distance_field_.clearance(wx, wy);
      if (clearance < 0.0) {  // outside the local costmap window
        feasible = false;
        break;
      }
      travelled += std::hypot(wx - previous_x, wy - previous_y);
      previous_x = wx;
      previous_y = wy;
      if (travelled <= clearance_horizon_) {
        min_clearance_near = std::min(min_clearance_near, clearance);
      }
      min_clearance = std::min(min_clearance, clearance);
      if (clearance < collision_margin_) {
        feasible = false;
        break;
      }
    }

    candidate.final_yaw = theta;
    candidate.min_clearance = std::isfinite(min_clearance) ? min_clearance : 0.0;
    candidate.score_clearance = std::isfinite(min_clearance_near) ?
      min_clearance_near : candidate.min_clearance;
    candidate.feasible = feasible;

    if (feasible && safety_stop_constraint_) {
      // The robot must still be able to brake to a full stop with the
      // remaining clearance; this is the usual DWA "admissible velocity" test.
      const double stopping_distance =
        v * v / (2.0 * brake_decel) + std::fabs(v) * control_period_;
      if (candidate.min_clearance < stopping_distance) {
        candidate.feasible = false;
      }
    }
    if (feasible && closing_aware_stop_ && v > 1e-3) {
      // The costmap lags one update behind a moving obstacle, so the fresh scan
      // range is used as an upper bound on the usable gap. Only the beams of
      // the *frontal* sector are considered: pillars passing by the side of a
      // corridor must not throttle the robot (that was measured as a 36 %
      // slowdown in the cluttered field).
      const double closing = std::max(0.0, risk_estimator_.filteredClosingRate());
      const bool frontal = std::abs(scan_summary_.threat_bearing) < 0.6;
      double gap = candidate.min_clearance;
      if (frontal && std::isfinite(scan_summary_.threat_range)) {
        gap = std::min(gap, std::max(0.0, scan_summary_.threat_range - collision_margin_));
      }
      // (i) static part: the gap must cover the ego stopping distance with a
      //     fixed safety margin, whatever the obstacle is doing.
      if (gap < v * v / (2.0 * brake_decel) + std::fabs(v) * control_period_ +
        closing_stop_margin_) {
        candidate.feasible = false;
      }
      // (i-b) hard standoff: creeping forward at 0.1 m/s is what brought the
      //       robot into contact in the crossing scene, so no forward motion
      //       below the standoff gap at all (backing off is still allowed).
      if (frontal && std::isfinite(scan_summary_.threat_range) &&
        scan_summary_.threat_range - collision_margin_ < standoff_gap_ && v > 0.05)
      {
        candidate.feasible = false;
      }
      // (ii) relative part: an approaching obstacle eats the gap while the
      //      robot brakes, so the time to contact must cover the stopping time.
      if (frontal && closing > 0.15) {
        const double time_to_contact = gap / std::max(v + closing, 1e-3);
        const double time_to_stop = v / brake_decel + control_period_ + closing_stop_margin_;
        if (time_to_contact < time_to_stop) {
          candidate.feasible = false;
        }
      }
    }
  }
}

void AdaptiveDwaController::scoreCandidates(const geometry_msgs::msg::PoseStamped & pose)
{
  const double yaw0 = tf2::getYaw(pose.pose.orientation);
  double goal_bearing = 0.0;
  if (local_goal_valid_) {
    goal_bearing = normalizeAngle(
      std::atan2(
        local_goal_.pose.position.y - pose.pose.position.y,
        local_goal_.pose.position.x - pose.pose.position.x) - yaw0);
  }

  double h_min = std::numeric_limits<double>::max();
  double h_max = std::numeric_limits<double>::lowest();
  double p_min = std::numeric_limits<double>::max();
  double p_max = std::numeric_limits<double>::lowest();
  const double progress_scale = std::max(2.0 * effective_lookahead_, 1e-3);
  double v_min = std::numeric_limits<double>::max();
  double v_max = std::numeric_limits<double>::lowest();
  double d_min = std::numeric_limits<double>::max();
  double d_max = std::numeric_limits<double>::lowest();
  int feasible_count = 0;

  for (auto & candidate : candidates_) {
    if (!candidate.feasible) {
      continue;
    }
    ++feasible_count;
    candidate.heading_raw =
      0.5 * (1.0 + std::cos(normalizeAngle(candidate.final_yaw - goal_bearing)));
    candidate.velocity_raw =
      std::fabs(candidate.v) / std::max(max_vel_x_ * speed_limit_scale_, 1e-3);
    candidate.clearance_raw =
      std::min(candidate.score_clearance, clearance_cap_) / std::max(clearance_cap_, 1e-3);
    // Path-progress critic: without it the clearance critic rewards standing
    // still, because the current pose always has the largest free distance.
    double end_distance = progress_scale;
    if (!candidate.points.empty() && local_goal_valid_) {
      end_distance = std::hypot(
        candidate.points.back().x - local_goal_.pose.position.x,
        candidate.points.back().y - local_goal_.pose.position.y);
    }
    candidate.progress_raw = 1.0 - std::min(end_distance, progress_scale) / progress_scale;

    h_min = std::min(h_min, candidate.heading_raw);
    h_max = std::max(h_max, candidate.heading_raw);
    p_min = std::min(p_min, candidate.progress_raw);
    p_max = std::max(p_max, candidate.progress_raw);
    v_min = std::min(v_min, candidate.velocity_raw);
    v_max = std::max(v_max, candidate.velocity_raw);
    d_min = std::min(d_min, candidate.clearance_raw);
    d_max = std::max(d_max, candidate.clearance_raw);
  }

  best_candidate_ = Candidate();
  best_candidate_.score = std::numeric_limits<double>::lowest();

  if (feasible_count == 0) {
    best_candidate_.feasible = true;
    best_candidate_.v = 0.0;
    best_candidate_.w = 0.0;
    return;
  }

  for (auto & candidate : candidates_) {
    if (!candidate.feasible) {
      candidate.score = std::numeric_limits<double>::lowest();
      continue;
    }
    const double heading_norm =
      normalizeValue(candidate.heading_raw, h_min, h_max, 0.05);
    const double progress_norm =
      normalizeValue(candidate.progress_raw, p_min, p_max, 0.10 / progress_scale);
    const double velocity_norm =
      normalizeValue(candidate.velocity_raw, v_min, v_max, 0.05);
    const double clearance_norm = normalizeValue(
      candidate.clearance_raw, d_min, d_max,
      clearance_min_span_ / std::max(clearance_cap_, 1e-3));

    candidate.score =
      progress_weight_ * progress_norm +
      heading_weight_ * heading_norm +
      velocity_weight_ * velocity_norm +
      adaptation_.obstacle_weight * clearance_norm;

    if (candidate.score > best_candidate_.score + 1e-9 ||
      (std::fabs(candidate.score - best_candidate_.score) <= 1e-9 &&
      candidate.min_clearance > best_candidate_.min_clearance))
    {
      best_candidate_ = candidate;
    }
  }
}

geometry_msgs::msg::TwistStamped AdaptiveDwaController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("AdaptiveDwaController: parent node expired");
  }
  const auto start_time = std::chrono::steady_clock::now();
  const double cpu_start = threadCpuSeconds();
  const double proc_start = processCpuSeconds();
  const rclcpp::Time stamp = node->now();

  RCLCPP_DEBUG_THROTTLE(
    logger_, *node->get_clock(), 2000,
    "[FollowPath] pose frame='%s' (%.2f, %.2f, yaw %.2f) | plan frame='%s' local_goal=(%.2f, %.2f)",
    pose.header.frame_id.c_str(), pose.pose.position.x, pose.pose.position.y,
    2.0 * std::atan2(pose.pose.orientation.z, pose.pose.orientation.w),
    path_.header.frame_id.c_str(),
    local_goal_.pose.position.x, local_goal_.pose.position.y);

  // ---------- Step 1: lidar summary -> F_t ----------
  ScanSummary summary;
  double scan_stamp = 0.0;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (latest_scan_) {
      summary = summarizeScan(
        latest_scan_->ranges, latest_scan_->angle_min, latest_scan_->angle_increment,
        config_.fov_half_angle, config_.free_space_threshold, config_.scan_range_max,
        8, config_.threat_percentile);
      scan_stamp = rclcpp::Time(latest_scan_->header.stamp).seconds();
    }
  }
  if (!latest_scan_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node->get_clock(), 2000,
      "No laser scan received on '%s', falling back to a zero free-space ratio",
      scan_topic_.c_str());
  } else if ((stamp.seconds() - scan_stamp) > max_scan_age_) {
    summary.valid = false;
  }
  scan_summary_ = summary;

  // ---------- Step 2/3: dynamic risk R_t and joint adaptation ----------
  double dt_risk = control_period_;
  if (last_cycle_time_ > 0.0) {
    dt_risk = clampValue(stamp.seconds() - last_cycle_time_, 1e-3, 0.5);
  }
  last_cycle_time_ = stamp.seconds();

  const double risk = risk_estimator_.update(summary, velocity.linear.x, dt_risk);
  adaptation_ = computeAdaptation(
    config_, summary.free_ratio, risk, risk_estimator_.normalizedClosingRisk());

  // Ablation switches: freeze one of the two adaptation laws on request.
  if (!horizon_adaptation_enabled_) {
    adaptation_.horizon = config_.horizon_nominal;
  }
  if (!weight_adaptation_enabled_) {
    adaptation_.obstacle_weight = config_.weight_base;
  } else if (weight_law_ == "scaled") {
    // Proportional (multiplicative) risk scaling, as used by the
    // risk-adaptive-weight DWA family: the whole critic scale is stretched,
    // not shifted, so the relative ordering of the remaining terms is kept.
    adaptation_.obstacle_weight =
      config_.weight_base * (1.0 + weight_scale_gain_ * adaptation_.risk);
  }

  // ---------- Step 4: local goal from the global plan ----------
  if (!updateLocalGoal(pose)) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node->get_clock(), 2000, "Empty global plan: publishing a zero velocity");
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = stamp;
    cmd.header.frame_id = robot_frame_;
    return cmd;
  }

  // ---------- Step 5: distance field + variable-horizon rollouts ----------
  buildDistanceField();
  sampleDynamicWindow(velocity.linear.x, velocity.angular.z);
  simulate(pose);
  scoreCandidates(pose);

  // ---------- Step 6: command + diagnostics ----------
  const auto end_time = std::chrono::steady_clock::now();
  const double latency_ms =
    std::chrono::duration<double, std::milli>(end_time - start_time).count();
  const double cpu_ms = 1e3 * (threadCpuSeconds() - cpu_start);
  const double proc_cpu_ms = 1e3 * (processCpuSeconds() - proc_start);

  publishVisualization(pose, adaptation_);
  publishMetrics(adaptation_, latency_ms, cpu_ms, proc_cpu_ms);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = stamp;
  cmd.header.frame_id = robot_frame_;
  cmd.twist.linear.x = best_candidate_.v;
  cmd.twist.angular.z = best_candidate_.w;

  // Command smoother: the dynamic window already constrains the *samples* to
  // reachable velocities, but the measured velocity can lag behind the last
  // command (wheel slip, latency). Clamping the increment of the published
  // command keeps the acceleration profile of a real platform feasible.
  if (command_accel_limit_ && has_last_command_) {
    const double dt = std::min(std::max(stamp.seconds() - last_command_time_, 1e-3), 0.5);
    cmd.twist.linear.x = last_command_.linear.x + clampValue(
      cmd.twist.linear.x - last_command_.linear.x, -acc_lim_x_ * dt, acc_lim_x_ * dt);
    cmd.twist.angular.z = last_command_.angular.z + clampValue(
      cmd.twist.angular.z - last_command_.angular.z, -acc_lim_theta_ * dt, acc_lim_theta_ * dt);
  }
  last_command_ = cmd.twist;
  last_command_time_ = stamp.seconds();
  has_last_command_ = true;

  publishOptimalTrajectory(cmd);

  if (best_candidate_.score == std::numeric_limits<double>::lowest()) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node->get_clock(), 1000,
      "No admissible trajectory in the dynamic window: commanding a stop");
  }
  return cmd;
}

void AdaptiveDwaController::publishVisualization(
  const geometry_msgs::msg::PoseStamped & pose,
  const AdaptationOutput & adaptation)
{
  if (!publish_trajectories_ || !traj_pub_ || !traj_pub_->is_activated()) {
    return;
  }

  auto node = node_.lock();
  if (!node) {
    return;
  }

  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);

  int id = 0;
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = global_frame_;
  marker.header.stamp = node->now();
  marker.ns = "adaptive_dwa_samples";
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.015;
  marker.pose.orientation.w = 1.0;

  size_t feasible = 0;
  for (const auto & candidate : candidates_) {
    feasible += candidate.feasible ? 1U : 0U;
  }
  const size_t stride = std::max<size_t>(1, feasible / 120);

  size_t seen = 0;
  double score_low = std::numeric_limits<double>::max();
  double score_high = std::numeric_limits<double>::lowest();
  for (const auto & candidate : candidates_) {
    if (!candidate.feasible) {
      continue;
    }
    score_low = std::min(score_low, candidate.score);
    score_high = std::max(score_high, candidate.score);
  }

  for (const auto & candidate : candidates_) {
    if (!candidate.feasible) {
      continue;
    }
    if ((seen++ % stride) != 0) {
      continue;
    }
    marker.id = id++;
    marker.points = candidate.points;
    const double t = score_high - score_low > 1e-6 ?
      (candidate.score - score_low) / (score_high - score_low) : 0.5;
    marker.color.r = static_cast<float>(1.0 - t);
    marker.color.g = static_cast<float>(t);
    marker.color.b = 0.1F;
    marker.color.a = 0.35F;
    markers.markers.push_back(marker);
  }

  if (!best_candidate_.points.empty()) {
    visualization_msgs::msg::Marker best;
    best.header = marker.header;
    best.ns = "adaptive_dwa_best";
    best.id = 0;
    best.type = visualization_msgs::msg::Marker::LINE_STRIP;
    best.action = visualization_msgs::msg::Marker::ADD;
    best.scale.x = 0.06;
    best.color.r = 0.1F;
    best.color.g = 0.9F;
    best.color.b = 1.0F;
    best.color.a = 1.0F;
    best.pose.orientation.w = 1.0;
    best.points = best_candidate_.points;
    markers.markers.push_back(best);
  }

  visualization_msgs::msg::Marker text;
  text.header = marker.header;
  text.ns = "adaptive_dwa_info";
  text.id = 0;
  text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text.action = visualization_msgs::msg::Marker::ADD;
  text.pose.position = pose.pose.position;
  text.pose.position.z = 1.4;
  text.scale.z = 0.18;
  text.color.r = 1.0F;
  text.color.g = 1.0F;
  text.color.b = 1.0F;
  text.color.a = 1.0F;
  char buffer[256];
  std::snprintf(
    buffer, sizeof(buffer), "T=%.2fs  w_obs=%.2f\nF=%.2f  R=%.2f",
    adaptation.horizon, adaptation.obstacle_weight, adaptation.free_ratio, adaptation.risk);
  text.text = buffer;
  markers.markers.push_back(text);

  if (local_goal_valid_) {
    visualization_msgs::msg::Marker goal;
    goal.header = marker.header;
    goal.ns = "adaptive_dwa_local_goal";
    goal.id = 0;
    goal.type = visualization_msgs::msg::Marker::SPHERE;
    goal.action = visualization_msgs::msg::Marker::ADD;
    goal.pose = local_goal_.pose;
    goal.pose.position.z = 0.25;
    goal.scale.x = 0.2;
    goal.scale.y = 0.2;
    goal.scale.z = 0.2;
    goal.color.r = 1.0F;
    goal.color.g = 0.85F;
    goal.color.b = 0.0F;
    goal.color.a = 0.9F;
    markers.markers.push_back(goal);
  }

  traj_pub_->publish(markers);
}

void AdaptiveDwaController::publishOptimalTrajectory(
  const geometry_msgs::msg::TwistStamped & cmd)
{
  if (!optimal_path_pub_ || !optimal_path_pub_->is_activated()) {
    return;
  }
  auto node = node_.lock();
  if (!node || best_candidate_.points.empty()) {
    return;
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = cmd.header.stamp;
  path.poses.reserve(best_candidate_.points.size());
  for (const auto & point : best_candidate_.points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position = point;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  // Last pose carries the predicted heading, useful when inspecting the rollout.
  if (path.poses.size() > 1) {
    path.poses.back().pose.orientation.z = std::sin(best_candidate_.final_yaw / 2.0);
    path.poses.back().pose.orientation.w = std::cos(best_candidate_.final_yaw / 2.0);
  }
  optimal_path_pub_->publish(path);
}

void AdaptiveDwaController::setHorizonAdaptation(bool enable)
{
  horizon_adaptation_enabled_ = enable;
  RCLCPP_INFO(
    logger_, "[%s] horizon adaptation %s", plugin_name_.c_str(),
    enable ? "enabled" : "disabled (T fixed to T0)");
}

void AdaptiveDwaController::setWeightAdaptation(bool enable)
{
  weight_adaptation_enabled_ = enable;
  RCLCPP_INFO(
    logger_, "[%s] obstacle weight adaptation %s", plugin_name_.c_str(),
    enable ? "enabled" : "disabled (w fixed to w0)");
}

void AdaptiveDwaController::publishMetrics(
  const AdaptationOutput & adaptation, double latency_ms, double cpu_ms,
  double proc_cpu_ms)
{
  if (!publish_metrics_ || !metrics_pub_ || !metrics_pub_->is_activated()) {
    return;
  }

  std_msgs::msg::Float64MultiArray message;
  message.layout.data_offset = 0;
  const char * labels[] = {
    "free_ratio", "min_range", "range_rate", "risk", "horizon", "obstacle_weight",
    "candidates", "has_solution", "best_score", "cmd_v", "cmd_w", "latency_ms",
    "min_horizon", "cpu_ms", "proc_cpu_ms"};
  std_msgs::msg::MultiArrayDimension dim;
  dim.size = 1;
  dim.stride = 1;
  for (const char * label : labels) {
    dim.label = label;
    message.layout.dim.push_back(dim);
  }

  int feasible_count = 0;
  for (const auto & candidate : candidates_) {
    feasible_count += candidate.feasible ? 1 : 0;
  }

  message.data = {
    adaptation.free_ratio,
    std::isfinite(scan_summary_.min_range) ? scan_summary_.min_range : config_.scan_range_max,
    risk_estimator_.rangeRate(),
    adaptation.risk,
    adaptation.horizon,
    adaptation.obstacle_weight,
    static_cast<double>(candidates_.size()),
    static_cast<double>(feasible_count),
    best_candidate_.score,
    best_candidate_.v,
    best_candidate_.w,
    latency_ms,
    adaptation.min_horizon,
    cpu_ms,
    proc_cpu_ms};
  metrics_pub_->publish(message);
}

}  // namespace adaptive_dwa

PLUGINLIB_EXPORT_CLASS(adaptive_dwa::AdaptiveDwaController, nav2_core::Controller)
