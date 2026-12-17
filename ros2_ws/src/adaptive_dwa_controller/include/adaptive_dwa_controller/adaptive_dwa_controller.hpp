// Copyright 2026. Course project: rule-based adaptive DWA for Nav2.
//
// Non-intrusive nav2_core::Controller plugin implementing the rule-driven
// adaptive DWA described in the paper:
//   F_t  -> local free space ratio      (lidar, frontal sector)
//   R_t  -> dynamic approach risk       (range closing rate, normalised)
//   T_t  -> adaptive prediction horizon (free space / risk driven, braking bound)
//   w_t  -> adaptive obstacle weight    (risk driven)

#ifndef ADAPTIVE_DWA_CONTROLLER__ADAPTIVE_DWA_CONTROLLER_HPP_
#define ADAPTIVE_DWA_CONTROLLER__ADAPTIVE_DWA_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "adaptive_dwa_controller/adaptation_core.hpp"
#include "adaptive_dwa_controller/local_distance_field.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace adaptive_dwa
{

class AdaptiveDwaController : public nav2_core::Controller
{
public:
  AdaptiveDwaController() = default;
  ~AdaptiveDwaController() override = default;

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

protected:
  /// One evaluated (v, w) sample of the dynamic window.
  struct Candidate
  {
    double v{0.0};
    double w{0.0};
    double score{0.0};
    double heading_raw{0.0};
    double progress_raw{0.0};
    double velocity_raw{0.0};
    double clearance_raw{0.0};
    double score_clearance{0.0};
    double min_clearance{0.0};
    double final_yaw{0.0};
    bool feasible{false};
    std::vector<geometry_msgs::msg::Point> points;
  };

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  bool updateLocalGoal(const geometry_msgs::msg::PoseStamped & pose);
  void buildDistanceField();
  void sampleDynamicWindow(double v_curr, double w_curr);
  void simulate(const geometry_msgs::msg::PoseStamped & pose);
  void scoreCandidates(const geometry_msgs::msg::PoseStamped & pose);
  void publishVisualization(
    const geometry_msgs::msg::PoseStamped & pose,
    const AdaptationOutput & adaptation);
  void publishMetrics(
    const AdaptationOutput & adaptation, double latency_ms, double cpu_ms,
    double proc_cpu_ms);
  void publishOptimalTrajectory(const geometry_msgs::msg::TwistStamped & cmd);
  void setHorizonAdaptation(bool enable);
  void setWeightAdaptation(bool enable);

  template<typename T>
  T declareOrGet(const std::string & key, const T & default_value);

  // ROS
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("adaptive_dwa_controller")};
  std::string plugin_name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_{nullptr};
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string global_frame_;
  std::string robot_frame_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;

  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    traj_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr
    metrics_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr optimal_path_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr horizon_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr weight_service_;

  // Parameters
  AdaptationConfig config_;
  std::string scan_topic_{"/scan"};
  double lookahead_dist_{1.2};
  double max_vel_x_{0.45};
  double min_vel_x_{0.0};
  double max_vel_theta_{1.6};
  double acc_lim_x_{1.2};
  double acc_lim_theta_{3.0};
  int vx_samples_{15};
  int vth_samples_{31};
  double sim_time_step_{0.1};
  double control_period_{0.1};
  double heading_weight_{1.0};
  double progress_weight_{1.0};
  bool risk_gate_enabled_{true};
  double risk_gate_threshold_{0.60};
  double velocity_weight_{0.35};
  double clearance_cap_{2.0};
  double clearance_horizon_{1.5};
  double clearance_min_span_{0.15};
  double effective_lookahead_{1.2};
  double collision_margin_{0.02};
  bool treat_unknown_as_obstacle_{false};
  bool safety_stop_constraint_{true};
  // Closing-aware admissible-velocity test: the stock check only accounts for
  // the ego braking distance, which is blind to an obstacle that keeps closing
  // while the robot brakes. When enabled, a candidate is rejected unless
  // d / (v + v_close) >= v / a + dt + margin, i.e. unless the *relative*
  // stopping time fits into the current time-to-contact.
  bool closing_aware_stop_{false};
  // Reaction margin of the relative-motion braking test: the command is
  // acceleration-limited and the costmap is one update behind, so the pure
  // "time to stop" leaves no physical buffer.
  double closing_stop_margin_{0.20};
  // Hard standoff: never advance while the frontal range is below this gap,
  // whatever the speed is (creeping into a moving obstacle is what the
  // previous builds did right before contact).
  double standoff_gap_{0.24};
  // Obstacle-weight law: "additive" (w0 + k3 R) or "scaled" (w0 (1 + k R)),
  // the latter matching the risk-adaptive-weight family (RA-DWA).
  std::string weight_law_{"additive"};
  double weight_scale_gain_{4.0};
  bool publish_trajectories_{true};
  bool publish_metrics_{true};
  double max_scan_age_{0.5};
  std::string trajectory_topic_{"local_trajectories"};
  std::string metrics_topic_{"adaptation_metrics"};
  double speed_limit_scale_{1.0};
  bool command_accel_limit_{true};
  bool horizon_adaptation_enabled_{true};
  bool weight_adaptation_enabled_{true};
  std::string optimal_path_topic_{"optimal_trajectory"};

  // State
  nav_msgs::msg::Path path_;
  geometry_msgs::msg::PoseStamped local_goal_;
  bool local_goal_valid_{false};
  RiskEstimator risk_estimator_;
  AdaptationOutput adaptation_;
  LocalDistanceField distance_field_;
  std::vector<Candidate> candidates_;
  Candidate best_candidate_;
  ScanSummary scan_summary_;
  double last_cycle_time_{0.0};
  geometry_msgs::msg::Twist last_command_;
  bool has_last_command_{false};
  double last_command_time_{0.0};
};

}  // namespace adaptive_dwa

#endif  // ADAPTIVE_DWA_CONTROLLER__ADAPTIVE_DWA_CONTROLLER_HPP_
