// Copyright 2026. Course project: adaptive DWA for Nav2.
//
// See profiled_controller.hpp. The wrapper is intentionally thin: it exists so
// that DWB / MPPI / RPP are measured with exactly the same instrumentation as
// the proposed controller (same code path, same topic, same recorder).

#include "adaptive_dwa_controller/profiled_controller.hpp"

#include <sys/resource.h>

#include <chrono>
#include <ctime>
#include <limits>
#include <stdexcept>
#include <string>

#include "nav2_util/node_utils.hpp"

namespace adaptive_dwa
{

namespace
{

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

}  // namespace

void ProfiledController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("ProfiledController: parent node expired");
  }
  node_ = parent;
  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  inner_plugin_ = declareOrGet<std::string>("inner_plugin", "");
  metrics_topic_ = declareOrGet<std::string>("metrics_topic", metrics_topic_);
  publish_metrics_ = declareOrGet<bool>("publish_metrics", publish_metrics_);

  if (inner_plugin_.empty()) {
    throw std::runtime_error(
            "ProfiledController: parameter '" + plugin_name_ +
            ".inner_plugin' must name a nav2_core::Controller plugin");
  }

  loader_ = std::make_shared<pluginlib::ClassLoader<nav2_core::Controller>>(
    "nav2_core", "nav2_core::Controller");
  inner_ = loader_->createSharedInstance(inner_plugin_);
  inner_->configure(parent, name, tf, costmap_ros);

  metrics_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
    metrics_topic_, rclcpp::QoS(10));

  RCLCPP_INFO(
    logger_, "[%s] profiling wrapper ready, inner plugin = %s", plugin_name_.c_str(),
    inner_plugin_.c_str());
}

template<typename T>
T ProfiledController::declareOrGet(const std::string & key, const T & default_value)
{
  auto node = node_.lock();
  const std::string full_key = plugin_name_ + "." + key;
  nav2_util::declare_parameter_if_not_declared(node, full_key, rclcpp::ParameterValue(default_value));
  return node->get_parameter(full_key).get_value<T>();
}

void ProfiledController::cleanup()
{
  if (inner_) {
    inner_->cleanup();
  }
  metrics_pub_.reset();
  inner_.reset();
}

void ProfiledController::activate()
{
  if (inner_) {
    inner_->activate();
  }
}

void ProfiledController::deactivate()
{
  if (inner_) {
    inner_->deactivate();
  }
}

void ProfiledController::setPlan(const nav_msgs::msg::Path & path)
{
  if (inner_) {
    inner_->setPlan(path);
  }
}

void ProfiledController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (inner_) {
    inner_->setSpeedLimit(speed_limit, percentage);
  }
}

bool ProfiledController::cancel()
{
  return inner_ ? inner_->cancel() : true;
}

geometry_msgs::msg::TwistStamped ProfiledController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  if (!inner_) {
    throw std::runtime_error("ProfiledController: inner controller not configured");
  }

  const auto wall_start = std::chrono::steady_clock::now();
  const double cpu_start = threadCpuSeconds();
  const double proc_start = processCpuSeconds();

  geometry_msgs::msg::TwistStamped cmd =
    inner_->computeVelocityCommands(pose, velocity, goal_checker);

  const auto wall_end = std::chrono::steady_clock::now();
  const double cpu_end = threadCpuSeconds();
  const double proc_end = processCpuSeconds();
  const double wall_ms =
    std::chrono::duration<double, std::milli>(wall_end - wall_start).count();
  const double cpu_ms = 1e3 * (cpu_end - cpu_start);
  const double proc_cpu_ms = 1e3 * (proc_end - proc_start);

  ++cycles_;
  publishMetrics(cmd, wall_ms, cpu_ms, proc_cpu_ms);
  return cmd;
}

void ProfiledController::publishMetrics(
  const geometry_msgs::msg::TwistStamped & cmd, double wall_ms, double cpu_ms,
  double proc_cpu_ms)
{
  if (!publish_metrics_ || !metrics_pub_) {
    return;
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std_msgs::msg::Float64MultiArray message;
  message.layout.data_offset = 0;
  // Same slot layout as the proposed controller, so the recorder picks the
  // latency out of index 11 without any per-method special case. The
  // adaptation-specific slots stay NaN: a stock controller has no adapted
  // horizon or weight to report.
  message.data = {
    nan, nan, nan, nan, nan, nan, nan, nan, nan,
    cmd.twist.linear.x, cmd.twist.angular.z,
    wall_ms, nan, cpu_ms, proc_cpu_ms};
  metrics_pub_->publish(message);
}

}  // namespace adaptive_dwa

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(adaptive_dwa::ProfiledController, nav2_core::Controller)
