// Copyright (c) 2024 Open Navigation LLC
// Copyright (c) 2024 Alberto J. Tudela Rold�n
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


#ifndef OPENNAV_DOCKING__CONTROLLER_HPP_
#define OPENNAV_DOCKING__CONTROLLER_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float64.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_costmap_2d/costmap_topic_collision_checker.hpp"
#include "nav2_graceful_controller/smooth_control_law.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_util/lifecycle_node.hpp"

namespace opennav_docking
{
/**
 * @class opennav_docking::Controller
 * @brief Default control law for approaching a dock target
 */
class Controller
{
public:
  /**
   * @brief Create a controller instance. Configure ROS 2 parameters.
   *
   * @param node Lifecycle node
   * @param tf tf2_ros TF buffer
   * @param fixed_frame Fixed frame
   * @param base_frame Robot base frame
   */
  Controller(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, std::shared_ptr<tf2_ros::Buffer> tf,
    std::string fixed_frame, std::string base_frame);

  /**
   * @brief A destructor for opennav_docking::Controller
   */
  ~Controller();

  /**
   * @brief Compute a velocity command using control law.
   * @param pose Target pose, in robot centric coordinates.
   * @param cmd Command velocity.
   * @param is_docking If true, robot is docking. If false, robot is undocking.
   * @param backward If true, robot will drive backwards to goal.
   * @returns True if command is valid, false otherwise.
   */
  bool computeVelocityCommand(
    const geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & cmd, bool is_docking,
    bool backward = false);

  // Enable one continuous OpenNav pallet-axis action (ALIGN -> INSERT -> REAR).
  // Disabled for all ordinary docks and undocking actions.
  void startPalletDocking(bool enabled);
  bool palletAxisActive() const { return pallet_action_active_; }
  // Exactly one DockRobot action: FRONT entrance -> REAR LiDAR post plane.
  // Returns true only when OpenNav itself has reached the rear-plane goal.
  bool palletRearGoalReached();

  /**
   * @brief Perform a command for in-place rotation.
   * @param angular_distance_to_heading Angular distance to goal.
   * @param current_velocity Current angular velocity.
   * @param dt Control loop duration [s].
   * @returns TwistStamped command for in-place rotation.
   */
  geometry_msgs::msg::Twist computeRotateToHeadingCommand(
    const double & angular_distance_to_heading,
    const geometry_msgs::msg::Twist & current_velocity,
    const double & dt);

protected:
  /**
   * @brief Check if a trajectory is collision free.
   *
   * @param target_pose Target pose, in robot centric coordinates.
   * @param is_docking If true, robot is docking. If false, robot is undocking.
   * @param backward If true, robot will drive backwards to goal.
   * @return True if trajectory is collision free.
   */
  bool isTrajectoryCollisionFree(
    const geometry_msgs::msg::Pose & target_pose, bool is_docking, bool backward = false);

  /**
   * @brief Callback executed when a parameter change is detected.
   *
   * @param event ParameterEvent message
   */
  rcl_interfaces::msg::SetParametersResult
  dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters);

  /**
   * @brief Configure the collision checker.
   *
   * @param node Lifecycle node
   * @param costmap_topic Costmap topic
   * @param footprint_topic Footprint topic
   * @param transform_tolerance Transform tolerance
   */
  void configureCollisionChecker(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    std::string costmap_topic, std::string footprint_topic, double transform_tolerance);

  enum class PalletPhase { ALIGN, RETREAT, INSERT, REAR };
  struct PalletStep
  {
    geometry_msgs::msg::Twist cmd;
    PalletPhase phase;
    double along_m;
    double lateral_m;
    double yaw_err_rad;
  };

  PalletStep computePalletStep(
    const geometry_msgs::msg::Pose & face_base, PalletPhase phase) const;
  bool isPalletTrajectoryCollisionFree(
    const geometry_msgs::msg::Pose & face_base,
    const geometry_msgs::msg::Pose & target_base,
    PalletPhase phase, bool is_docking,
    const geometry_msgs::msg::Twist & initial_cmd, double rear_remaining_m,
    bool correction_trial = false);
  static geometry_msgs::msg::Pose faceInSimulatedBase(
    const geometry_msgs::msg::Pose & face_base,
    double rx, double ry, double robot_yaw);
  void onPalletFace(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onPalletRear(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onPalletRearAxis(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  bool steeringAxisToBase(bool rear, geometry_msgs::msg::PoseStamped & local);
  // Gate and rear cache share pallet_face_mutex_. A new gate epoch discards
  // samples collected (or stamped) before the LiDAR crossed the front plane.
  void setPalletRearGate(bool enabled);
  void publishPalletRearGateLocked();  // caller holds pallet_face_mutex_
  void onPalletRearTarget(const std_msgs::msg::Float64::SharedPtr msg);
  void onPalletImu(const sensor_msgs::msg::Imu::SharedPtr msg);
  bool rearPlaneMetrics(double & axis_gap, double & lateral, double & yaw_error,
    bool smooth_axis = false);
  bool filterPalletPoseToBase(const geometry_msgs::msg::PoseStamped & measured,
    geometry_msgs::msg::Pose & filtered_fixed, bool & valid,
    geometry_msgs::msg::PoseStamped & filtered_base);

  // Only the pallet_dock action enables this logic. LiDAR's *same front face*
  // is republished in odom by Task Manager; IEKF/TF supplies the robot pose.
  bool pallet_axis_enabled_{false};
  bool pallet_action_active_{false};
  PalletPhase pallet_phase_{PalletPhase::ALIGN};
  double pallet_standoff_m_{0.60};
  double pallet_align_min_face_gap_m_{0.35};
  double pallet_retreat_m_{0.22};
  double pallet_align_v_mps_{0.035};
  double pallet_insert_v_mps_{0.025};
  double pallet_reverse_v_mps_{0.020};
  double pallet_align_w_max_{0.20};
  double pallet_insert_w_max_{0.08};
  double pallet_heading_k_{1.35};
  double pallet_lateral_k_{0.98};
  double pallet_lookahead_m_{0.30};
  // Angular PD uses fresh gyro Z to damp heading corrections. Missing IMU
  // samples never block docking: the controller falls back to geometric P.
  double pallet_gyro_damping_k_{0.18};
  double pallet_angular_accel_max_{0.25};
  double pallet_measurement_alpha_{0.30};
  // Legacy parameter retained for compatibility with existing YAML.
  double pallet_rear_heading_only_gap_m_{0.16};
  // Fixed-frame line captured at INSERT or RETREAT; reset per action/recovery.
  geometry_msgs::msg::PoseStamped pallet_locked_axis_{};
  bool pallet_locked_axis_valid_{false};
  double pallet_retreat_target_along_m_{0.0};
  double pallet_hold_heading_k_{0.65};
  double pallet_hold_w_max_{0.035};
  double pallet_goal_min_v_mps_{0.010};
  double pallet_previous_w_{0.0};
  bool pallet_previous_w_valid_{false};
  std::chrono::steady_clock::time_point pallet_previous_w_time_{};
  std::optional<std::chrono::steady_clock::time_point> pallet_blocked_since_;
  bool pallet_collision_retry_used_{false};
  std::optional<std::chrono::steady_clock::time_point> pallet_collision_retreat_since_;
  rclcpp::Time pallet_retry_front_after_{0, 0, RCL_ROS_TIME};
  // Separate steering line: same-pallet measurements may refine it; the
  // locked FRONT plane remains immutable for rear gate/collision identity.
  geometry_msgs::msg::PoseStamped pallet_steering_axis_{};
  bool pallet_steering_valid_{false};
  rclcpp::Time pallet_steering_front_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time pallet_steering_rear_stamp_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::Pose pallet_filtered_face_pose_{};
  bool pallet_filtered_face_valid_{false};
  geometry_msgs::msg::Pose pallet_filtered_rear_pose_{};
  bool pallet_filtered_rear_valid_{false};
  double pallet_entry_lateral_tol_m_{0.010};
  double pallet_entry_yaw_tol_rad_{0.017453292519943295};
  double pallet_front_edge_m_{0.15};
  double pallet_lateral_tol_m_{0.010};
  double pallet_yaw_tol_rad_{0.017453292519943295};
  std::string pallet_face_topic_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pallet_face_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pallet_rear_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pallet_rear_target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr pallet_imu_sub_;
  std::mutex pallet_imu_mutex_;
  double pallet_gyro_z_rad_s_{0.0};
  bool pallet_gyro_valid_{false};
  std::chrono::steady_clock::time_point pallet_imu_rx_time_{};
  std::mutex pallet_face_mutex_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_pallet_face_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_pallet_rear_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_pallet_rear_axis_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pallet_rear_axis_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pallet_rear_gate_pub_;
  bool pallet_rear_gate_open_{false};
  rclcpp::Time pallet_rear_gate_stamp_{0, 0, RCL_ROS_TIME};
  std::string pallet_rear_topic_{"/robot_task/pallet_dock_rear"};
  std::string pallet_rear_target_topic_{"/robot_task/pallet_rear_target_gap"};
  double pallet_lidar_forward_m_{0.105};
  double pallet_rear_gap_tol_m_{0.005};
  double pallet_rear_target_gap_m_{0.0};
  double pallet_rear_initial_target_gap_m_{0.0};

  // Dynamic parameters handler
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;
  std::mutex dynamic_params_lock_;

  rclcpp::Logger logger_{rclcpp::get_logger("Controller")};
  rclcpp::Clock::SharedPtr clock_;

  // Smooth control law
  std::unique_ptr<nav2_graceful_controller::SmoothControlLaw> control_law_;
  double k_phi_, k_delta_, beta_, lambda_;
  double slowdown_radius_, v_linear_min_, v_linear_max_, v_angular_max_;
  double rotate_to_heading_angular_vel_, rotate_to_heading_max_angular_accel_;

  // The trajectory of the robot while dock / undock for visualization / debug purposes
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;

  // Used for collision checking
  bool use_collision_detection_;
  double projection_time_;
  double simulation_time_step_;
  double dock_collision_threshold_;
  double transform_tolerance_;
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  std::unique_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
  std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> collision_checker_;
  std::string fixed_frame_, base_frame_;
};

}  // namespace opennav_docking

#endif  // OPENNAV_DOCKING__CONTROLLER_HPP_
