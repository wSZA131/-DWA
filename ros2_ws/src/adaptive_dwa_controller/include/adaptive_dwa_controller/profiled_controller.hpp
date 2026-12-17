// Copyright 2026. Course project: adaptive DWA for Nav2.
//
// Timing proxy for the *stock* Nav2 controllers used as external baselines
// (DWB, MPPI, RPP). Stock controllers do not report how long a control cycle
// takes, so every baseline is loaded through this thin wrapper, which
//
//   * forwards the whole nav2_core::Controller interface to the wrapped plugin,
//   * times the computeVelocityCommands() call (wall clock + thread CPU time),
//   * republishes the same /adaptation_metrics layout used by the proposed
//     controller, so the episode recorder measures every method identically.
//
// The wrapper adds one virtual call plus two clock reads per cycle, i.e. a few
// microseconds against a 66.7 ms control period (0.01 %).

#ifndef ADAPTIVE_DWA_CONTROLLER__PROFILED_CONTROLLER_HPP_
#define ADAPTIVE_DWA_CONTROLLER__PROFILED_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/buffer.h"

namespace adaptive_dwa
{

class ProfiledController : public nav2_core::Controller
{
public:
  ProfiledController() = default;
  ~ProfiledController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  bool cancel() override;

private:
  template<typename T>
  T declareOrGet(const std::string & key, const T & default_value);

  void publishMetrics(
    const geometry_msgs::msg::TwistStamped & cmd, double wall_ms, double cpu_ms,
    double proc_cpu_ms);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("profiled_controller")};
  std::string plugin_name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  std::shared_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  nav2_core::Controller::Ptr inner_;
  std::string inner_plugin_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_pub_;
  std::string metrics_topic_{"adaptation_metrics"};
  bool publish_metrics_{true};
  long cycles_{0};
};

}  // namespace adaptive_dwa

#endif  // ADAPTIVE_DWA_CONTROLLER__PROFILED_CONTROLLER_HPP_
