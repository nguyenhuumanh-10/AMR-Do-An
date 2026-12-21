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

#include <stdexcept>
#include <memory>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "opennav_docking/controller.hpp"
#include "opennav_docking/pallet_axis_feedback.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_2d_utils/conversions.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace opennav_docking
{

Controller::Controller(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, std::shared_ptr<tf2_ros::Buffer> tf,
  std::string fixed_frame, std::string base_frame)
: tf2_buffer_(tf), fixed_frame_(fixed_frame), base_frame_(base_frame)
{
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  nav2_util::declare_parameter_if_not_declared(
    node, "controller.k_phi", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.k_delta", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.beta", rclcpp::ParameterValue(0.4));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.lambda", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.v_linear_min", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.v_linear_max", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.v_angular_max", rclcpp::ParameterValue(0.75));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.slowdown_radius", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.rotate_to_heading_angular_vel", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.rotate_to_heading_max_angular_accel", rclcpp::ParameterValue(3.2));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.use_collision_detection", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.costmap_topic",
    rclcpp::ParameterValue(std::string("local_costmap/costmap_raw")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.footprint_topic", rclcpp::ParameterValue(
      std::string("local_costmap/published_footprint")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.transform_tolerance", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.projection_time", rclcpp::ParameterValue(5.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.simulation_time_step", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.dock_collision_threshold", rclcpp::ParameterValue(0.3));

  node->get_parameter("controller.k_phi", k_phi_);
  node->get_parameter("controller.k_delta", k_delta_);
  node->get_parameter("controller.beta", beta_);
  node->get_parameter("controller.lambda", lambda_);
  node->get_parameter("controller.v_linear_min", v_linear_min_);
  node->get_parameter("controller.v_linear_max", v_linear_max_);
  node->get_parameter("controller.v_angular_max", v_angular_max_);
  node->get_parameter("controller.slowdown_radius", slowdown_radius_);
  control_law_ = std::make_unique<nav2_graceful_controller::SmoothControlLaw>(
    k_phi_, k_delta_, beta_, lambda_, slowdown_radius_, v_linear_min_, v_linear_max_,
    v_angular_max_);

  // Add callback for dynamic parameters
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&Controller::dynamicParametersCallback, this, std::placeholders::_1));

  node->get_parameter("controller.use_collision_detection", use_collision_detection_);
  node->get_parameter("controller.projection_time", projection_time_);
  node->get_parameter("controller.simulation_time_step", simulation_time_step_);
  node->get_parameter("controller.transform_tolerance", transform_tolerance_);

  if (use_collision_detection_) {
    std::string costmap_topic, footprint_topic;
    node->get_parameter("controller.costmap_topic", costmap_topic);
    node->get_parameter("controller.footprint_topic", footprint_topic);
    node->get_parameter("controller.dock_collision_threshold", dock_collision_threshold_);
    configureCollisionChecker(node, costmap_topic, footprint_topic, transform_tolerance_);
  }

  node->get_parameter("controller.rotate_to_heading_angular_vel", rotate_to_heading_angular_vel_);
  node->get_parameter(
    "controller.rotate_to_heading_max_angular_accel", rotate_to_heading_max_angular_accel_);

  // Pallet controller is opt-in; unchanged default control for other docks.
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_axis_enabled", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_face_topic",
    rclcpp::ParameterValue(std::string("/robot_task/pallet_dock_face")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_standoff_m", rclcpp::ParameterValue(0.60));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_align_min_face_gap_m", rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_retreat_m", rclcpp::ParameterValue(0.22));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_align_v_mps", rclcpp::ParameterValue(0.035));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_insert_v_mps", rclcpp::ParameterValue(0.025));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_reverse_v_mps", rclcpp::ParameterValue(0.020));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_align_w_max", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_insert_w_max", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_heading_k", rclcpp::ParameterValue(1.35));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_lateral_k", rclcpp::ParameterValue(0.98));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_lookahead_m", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_gyro_damping_k", rclcpp::ParameterValue(0.18));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_angular_accel_max", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_measurement_alpha", rclcpp::ParameterValue(0.30));
  // Legacy parameter retained for compatibility; depth and steering are separate.
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_rear_heading_only_gap_m", rclcpp::ParameterValue(0.16));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_imu_topic", rclcpp::ParameterValue(std::string("/imu/data_raw")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_lateral_tol_m", rclcpp::ParameterValue(0.010));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_yaw_tol_deg", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_rear_topic",
    rclcpp::ParameterValue(std::string("/robot_task/pallet_dock_rear")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_lidar_forward_m", rclcpp::ParameterValue(0.105));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_rear_gap_tol_m", rclcpp::ParameterValue(0.005));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_rear_target_gap_m", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_rear_target_topic",
    rclcpp::ParameterValue(std::string("/robot_task/pallet_rear_target_gap")));

  node->get_parameter("controller.pallet_axis_enabled", pallet_axis_enabled_);
  node->get_parameter("controller.pallet_face_topic", pallet_face_topic_);
  node->get_parameter("controller.pallet_standoff_m", pallet_standoff_m_);
  node->get_parameter("controller.pallet_align_min_face_gap_m", pallet_align_min_face_gap_m_);
  node->get_parameter("controller.pallet_retreat_m", pallet_retreat_m_);
  node->get_parameter("controller.pallet_align_v_mps", pallet_align_v_mps_);
  node->get_parameter("controller.pallet_insert_v_mps", pallet_insert_v_mps_);
  node->get_parameter("controller.pallet_reverse_v_mps", pallet_reverse_v_mps_);
  node->get_parameter("controller.pallet_align_w_max", pallet_align_w_max_);
  node->get_parameter("controller.pallet_insert_w_max", pallet_insert_w_max_);
  node->get_parameter("controller.pallet_heading_k", pallet_heading_k_);
  node->get_parameter("controller.pallet_lateral_k", pallet_lateral_k_);
  node->get_parameter("controller.pallet_lookahead_m", pallet_lookahead_m_);
  node->get_parameter("controller.pallet_gyro_damping_k", pallet_gyro_damping_k_);
  node->get_parameter("controller.pallet_angular_accel_max", pallet_angular_accel_max_);
  node->get_parameter("controller.pallet_measurement_alpha", pallet_measurement_alpha_);
  node->get_parameter(
    "controller.pallet_rear_heading_only_gap_m", pallet_rear_heading_only_gap_m_);
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_hold_heading_k", rclcpp::ParameterValue(0.65));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_hold_w_max", rclcpp::ParameterValue(0.035));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_goal_min_v_mps", rclcpp::ParameterValue(0.010));
  node->get_parameter("controller.pallet_hold_heading_k", pallet_hold_heading_k_);
  node->get_parameter("controller.pallet_hold_w_max", pallet_hold_w_max_);
  node->get_parameter("controller.pallet_goal_min_v_mps", pallet_goal_min_v_mps_);
  if (pallet_axis_enabled_ && (!(pallet_measurement_alpha_ > 0.0 && pallet_measurement_alpha_ <= 1.0) ||
    !(pallet_angular_accel_max_ > 0.0) || !(pallet_lookahead_m_ > 0.0) ||
    !(pallet_retreat_m_ > 0.0) || !(pallet_reverse_v_mps_ > 0.0) ||
    !(pallet_hold_heading_k_ > 0.0) || !(pallet_hold_w_max_ > 0.0) ||
    !(pallet_align_v_mps_ > 0.0) || !(pallet_insert_v_mps_ > 0.0) ||
    !(pallet_align_w_max_ > 0.0) || !(pallet_insert_w_max_ > 0.0) ||
    !(pallet_goal_min_v_mps_ > 0.0) || !(pallet_heading_k_ > 0.0) ||
    !(pallet_lateral_k_ > 0.0) || !(pallet_gyro_damping_k_ >= 0.0) ||
    !(pallet_align_min_face_gap_m_ > 0.0 && pallet_align_min_face_gap_m_ < pallet_standoff_m_)))
  {
    throw std::invalid_argument("Invalid pallet alignment/filter parameters");
  }
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_entry_lateral_tol_m", rclcpp::ParameterValue(0.010));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_entry_yaw_tol_deg", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.pallet_front_edge_m", rclcpp::ParameterValue(0.15));
  node->get_parameter("controller.pallet_entry_lateral_tol_m", pallet_entry_lateral_tol_m_);
  double entry_yaw_deg;
  node->get_parameter("controller.pallet_entry_yaw_tol_deg", entry_yaw_deg);
  pallet_entry_yaw_tol_rad_ = entry_yaw_deg * M_PI / 180.0;
  node->get_parameter("controller.pallet_front_edge_m", pallet_front_edge_m_);
  if (pallet_axis_enabled_ && (!(pallet_front_edge_m_ > 0.0 &&
    pallet_front_edge_m_ < pallet_align_min_face_gap_m_) ||
    !(pallet_entry_lateral_tol_m_ > 0.0) || !(pallet_entry_yaw_tol_rad_ > 0.0)))
  {
    throw std::invalid_argument("Invalid pallet entry geometry or tolerances");
  }
  node->get_parameter("controller.pallet_lateral_tol_m", pallet_lateral_tol_m_);
  double yaw_tol_deg = 1.0;
  node->get_parameter("controller.pallet_yaw_tol_deg", yaw_tol_deg);
  pallet_yaw_tol_rad_ = yaw_tol_deg * M_PI / 180.0;
  node->get_parameter("controller.pallet_rear_topic", pallet_rear_topic_);
  node->get_parameter("controller.pallet_lidar_forward_m", pallet_lidar_forward_m_);
  node->get_parameter("controller.pallet_rear_gap_tol_m", pallet_rear_gap_tol_m_);
  node->get_parameter("controller.pallet_rear_target_gap_m", pallet_rear_target_gap_m_);
  pallet_rear_initial_target_gap_m_ = pallet_rear_target_gap_m_;
  node->get_parameter("controller.pallet_rear_target_topic", pallet_rear_target_topic_);

  pallet_rear_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    pallet_rear_topic_, rclcpp::QoS(10),
    std::bind(&Controller::onPalletRear, this, std::placeholders::_1));
  pallet_rear_target_sub_ = node->create_subscription<std_msgs::msg::Float64>(
    pallet_rear_target_topic_, rclcpp::QoS(10),
    std::bind(&Controller::onPalletRearTarget, this, std::placeholders::_1));
  pallet_rear_axis_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/robot_task/pallet_dock_rear_axis", rclcpp::QoS(10),
    std::bind(&Controller::onPalletRearAxis, this, std::placeholders::_1));
  pallet_face_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    pallet_face_topic_, rclcpp::QoS(10),
    std::bind(&Controller::onPalletFace, this, std::placeholders::_1));
  std::string pallet_imu_topic;
  node->get_parameter("controller.pallet_imu_topic", pallet_imu_topic);
  pallet_imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
    pallet_imu_topic, rclcpp::SensorDataQoS(),
    std::bind(&Controller::onPalletImu, this, std::placeholders::_1));

  // Geometry handshake only: Python receives the SAME locked FRONT plane
  // used by this controller. Empty frame means closed. No velocity publisher.
  pallet_rear_gate_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/robot_task/pallet_rear_gate", rclcpp::QoS(1).reliable().transient_local());
  trajectory_pub_ =
    node->create_publisher<nav_msgs::msg::Path>("docking_trajectory", 1);
}

Controller::~Controller()
{
  control_law_.reset();
  trajectory_pub_.reset();
  pallet_rear_gate_pub_.reset();
  pallet_face_sub_.reset();
  pallet_rear_sub_.reset();
  pallet_rear_axis_sub_.reset();
  pallet_rear_target_sub_.reset();
  pallet_imu_sub_.reset();
  collision_checker_.reset();
  costmap_sub_.reset();
  footprint_sub_.reset();
}

void Controller::onPalletFace(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(pallet_face_mutex_);
  const rclcpp::Time stamp(msg->header.stamp, clock_->get_clock_type());
  if (stamp.nanoseconds() == 0 || (latest_pallet_face_ && stamp <= rclcpp::Time(
      latest_pallet_face_->header.stamp, clock_->get_clock_type()))) return;
  latest_pallet_face_ = *msg;
}

void Controller::onPalletRear(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  // Outside, discard rear observations, not just their steering contribution.
  std::lock_guard<std::mutex> lock(pallet_face_mutex_);
  if (!pallet_rear_gate_open_) return;
  const rclcpp::Time stamp(msg->header.stamp, clock_->get_clock_type());
  // Source now publishes the ORIGINAL scan time, never heartbeat time.
  // Reject unknown time, pre-entry samples, and out-of-order updates.
  if (stamp.nanoseconds() == 0 || stamp < pallet_rear_gate_stamp_) return;
  if (latest_pallet_rear_ && stamp < rclcpp::Time(
      latest_pallet_rear_->header.stamp, clock_->get_clock_type())) return;
  latest_pallet_rear_ = *msg;
}

void Controller::onPalletRearAxis(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(pallet_face_mutex_);
  if (!pallet_rear_gate_open_) return;
  const rclcpp::Time stamp(msg->header.stamp, clock_->get_clock_type());
  if (stamp.nanoseconds() == 0 || stamp < pallet_rear_gate_stamp_) return;
  if (latest_pallet_rear_axis_ && stamp <= rclcpp::Time(
      latest_pallet_rear_axis_->header.stamp, clock_->get_clock_type())) return;
  latest_pallet_rear_axis_ = *msg;
}

bool Controller::steeringAxisToBase(bool rear, geometry_msgs::msg::PoseStamped & local)
{
  std::optional<geometry_msgs::msg::PoseStamped> measured;
  {
    std::lock_guard<std::mutex> lock(pallet_face_mutex_);
    measured = rear ? latest_pallet_rear_axis_ : latest_pallet_face_;
  }
  auto & last_stamp = rear ? pallet_steering_rear_stamp_ : pallet_steering_front_stamp_;
  try {
    if (measured) {
      const rclcpp::Time stamp(measured->header.stamp, clock_->get_clock_type());
      if (stamp.nanoseconds() > last_stamp.nanoseconds()) {
        // Python already used exact scan-time TF to construct the odom pose.
        // In this installation fixed_frame == odom. Transform different
        // frames at the original time, not the heartbeat time.
        if (measured->header.frame_id != fixed_frame_) {
          *measured = tf2_buffer_->transform(*measured, fixed_frame_,
            tf2::durationFromSec(transform_tolerance_));
        }
        const double yaw = tf2::getYaw(measured->pose.orientation);
        if (pallet_axis::finite(measured->pose.position.x, measured->pose.position.y, yaw)) {
          if (!pallet_steering_valid_) {
            pallet_steering_axis_ = rear && pallet_locked_axis_valid_ ?
              pallet_locked_axis_ : *measured;
            pallet_steering_valid_ = true;
          } else if (!rear && !pallet_locked_axis_valid_) {
            // FRONT axial location is needed until the entrance axis is latched.
            const double a = pallet_measurement_alpha_;
            auto & p = pallet_steering_axis_.pose;
            p.position.x += a*(measured->pose.position.x-p.position.x);
            p.position.y += a*(measured->pose.position.y-p.position.y);
            const double old = tf2::getYaw(p.orientation);
            const double h = old+a*pallet_axis::wrap(yaw-old);
            p.orientation.x = 0.; p.orientation.y = 0.;
            p.orientation.z = std::sin(h/2.); p.orientation.w = std::cos(h/2.);
          } else {
            // After latching, FRONT and REAR share the exact same normal.
            // Both can refine lateral position; neither can rotate the gate
            // or steering heading when only partial faces are visible.
            auto & p = pallet_steering_axis_.pose;
            const auto axis = pallet_axis::blendLateral(
              {p.position.x,p.position.y,tf2::getYaw(p.orientation)},
              {measured->pose.position.x,measured->pose.position.y,yaw},
              pallet_measurement_alpha_);
            p.position.x=axis.x; p.position.y=axis.y;
            p.orientation.x=0.; p.orientation.y=0.;
            p.orientation.z=std::sin(axis.yaw/2.); p.orientation.w=std::cos(axis.yaw/2.);
          }
          last_stamp = stamp;
          RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
            "PALLET_STEERING_LIDAR: source=%s stamp_ns=%lld axis_yaw=%+.2fdeg",
            rear ? "REAR_INNER_EDGES" : "FRONT_INNER_EDGES",
            static_cast<long long>(stamp.nanoseconds()),
            tf2::getYaw(pallet_steering_axis_.pose.orientation)*180.0/M_PI);
        }
      }
    }
    if (!pallet_steering_valid_) return false;
    auto current = pallet_steering_axis_;
    current.header.stamp = rclcpp::Time(0);
    local = tf2_buffer_->transform(current, base_frame_, tf2::durationFromSec(transform_tolerance_));
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "PALLET_STEERING_TF_WAIT: %s", ex.what());
    return false;
  }
}

void Controller::publishPalletRearGateLocked()
{
  geometry_msgs::msg::PoseStamped gate;
  if (pallet_rear_gate_open_) {
    gate = pallet_locked_axis_;
  }
  // Same opening stamp for both controller and scan-time source gate.
  // An empty frame explicitly invalidates the previous plane.
  gate.header.stamp = pallet_rear_gate_stamp_;
  pallet_rear_gate_pub_->publish(gate);
}

void Controller::setPalletRearGate(bool enabled)
{
  std::lock_guard<std::mutex> lock(pallet_face_mutex_);
  if (pallet_rear_gate_open_ == enabled) return;
  latest_pallet_rear_.reset();
  latest_pallet_rear_axis_.reset();
  pallet_filtered_rear_valid_ = false;
  pallet_rear_gate_open_ = enabled;
  pallet_rear_gate_stamp_ = clock_->now();
  publishPalletRearGateLocked();
  if (enabled) {
    RCLCPP_INFO(logger_, "PALLET_REAR_GATE_OPEN: LiDAR crossed locked front plane");
  } else {
    RCLCPP_INFO(logger_, "PALLET_REAR_GATE_CLOSED: discard rear observations");
  }
}

void Controller::onPalletRearTarget(const std_msgs::msg::Float64::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(pallet_face_mutex_);
  if (pallet_action_active_ && std::isfinite(msg->data) &&
    msg->data >= 0.0 && msg->data <= 0.30)
  {
    pallet_rear_target_gap_m_ = msg->data;
  }
}

void Controller::onPalletImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!std::isfinite(msg->angular_velocity.z)) {
    return;
  }
  std::lock_guard<std::mutex> lock(pallet_imu_mutex_);
  pallet_gyro_z_rad_s_ = msg->angular_velocity.z;
  pallet_imu_rx_time_ = std::chrono::steady_clock::now();
  pallet_gyro_valid_ = true;
}

bool Controller::filterPalletPoseToBase(
  const geometry_msgs::msg::PoseStamped & measured,
  geometry_msgs::msg::Pose & filtered_fixed, bool & valid,
  geometry_msgs::msg::PoseStamped & filtered_base)
{
  try {
    auto fixed = measured;
    fixed.header.stamp = rclcpp::Time(0);
    if (fixed.header.frame_id != fixed_frame_) {
      fixed = tf2_buffer_->transform(fixed, fixed_frame_, tf2::durationFromSec(transform_tolerance_));
    }
    if (!valid) {
      filtered_fixed = fixed.pose;
      valid = true;
    } else {
      const double a = pallet_measurement_alpha_;
      filtered_fixed.position.x += a*(fixed.pose.position.x-filtered_fixed.position.x);
      filtered_fixed.position.y += a*(fixed.pose.position.y-filtered_fixed.position.y);
      const double old_yaw = tf2::getYaw(filtered_fixed.orientation);
      const double new_yaw = tf2::getYaw(fixed.pose.orientation);
      const double yaw = old_yaw + a*std::atan2(std::sin(new_yaw-old_yaw), std::cos(new_yaw-old_yaw));
      filtered_fixed.orientation.x = 0.0;
      filtered_fixed.orientation.y = 0.0;
      filtered_fixed.orientation.z = std::sin(yaw/2.0);
      filtered_fixed.orientation.w = std::cos(yaw/2.0);
    }
    fixed.header.stamp = rclcpp::Time(0);
    fixed.pose = filtered_fixed;
    filtered_base = tf2_buffer_->transform(fixed, base_frame_, tf2::durationFromSec(transform_tolerance_));
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "PALLET_FILTER_TF_WAIT: %s", ex.what());
    return false;
  }
}

bool Controller::rearPlaneMetrics(double & axis_gap, double & lateral, double & yaw_error,
  bool smooth_axis)
{
  std::optional<geometry_msgs::msg::PoseStamped> saved;
  {
    std::lock_guard<std::mutex> lock(pallet_face_mutex_);
    if (!pallet_rear_gate_open_) return false;
    saved = latest_pallet_rear_;
  }
  if (!saved) {
    return false;
  }
  geometry_msgs::msg::PoseStamped rear_base;
  try {
    saved->header.stamp = rclcpp::Time(0);
    tf2_buffer_->transform(
      *saved, rear_base, base_frame_, tf2::durationFromSec(transform_tolerance_));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "PALLET_REAR_TF_WAIT: %s", ex.what());
    return false;
  }
  const double heading = tf2::getYaw(rear_base.pose.orientation);
  const double c = std::cos(heading);
  const double sn = std::sin(heading);
  // Project from LiDAR origin at +0.105 m base_link, not from chassis front.
  // This is the signed distance to the plane of the two detected rear legs.
  axis_gap = c * (rear_base.pose.position.x - pallet_lidar_forward_m_) +
    sn * rear_base.pose.position.y;
  lateral = sn * rear_base.pose.position.x - c * rear_base.pose.position.y;
  yaw_error = -heading;
  if (smooth_axis) {
    geometry_msgs::msg::PoseStamped filtered;
    if (filterPalletPoseToBase(*saved, pallet_filtered_rear_pose_, pallet_filtered_rear_valid_, filtered)) {
      const double h = tf2::getYaw(filtered.pose.orientation);
      lateral = std::sin(h)*filtered.pose.position.x-std::cos(h)*filtered.pose.position.y;
      yaw_error = -h;
    }
  }
  return std::isfinite(axis_gap) && std::isfinite(lateral) && std::isfinite(yaw_error);
}

bool Controller::palletRearGoalReached()
{
  std::lock_guard<std::mutex> params_lock(dynamic_params_lock_);
  if (!pallet_action_active_ || pallet_phase_ != PalletPhase::REAR) {
    return false;
  }
  double gap = 0.0;
  double lateral = 0.0;
  double yaw = 0.0;
  if (!rearPlaneMetrics(gap, lateral, yaw)) {
    return false;
  }
  double target_gap = 0.0;
  {
    std::lock_guard<std::mutex> lock(pallet_face_mutex_);
    target_gap = pallet_rear_target_gap_m_;
  }
  // Same filtered steering reference as computeVelocityCommand. The
  // existing depth and final tolerances are unchanged; gate stays frozen.
  if (std::abs(gap - target_gap) <= pallet_rear_gap_tol_m_ && pallet_locked_axis_valid_) {
    try {
      auto locked = pallet_locked_axis_;
      locked.header.stamp = rclcpp::Time(0);
      const auto local = tf2_buffer_->transform(
        locked, base_frame_, tf2::durationFromSec(transform_tolerance_));
      const auto gate_step = computePalletStep(local.pose, PalletPhase::REAR);
      geometry_msgs::msg::PoseStamped steering;
      const auto step = steeringAxisToBase(true, steering) ?
        computePalletStep(steering.pose, PalletPhase::REAR) : gate_step;
      if (pallet_axis::rearAllowed(pallet_axis::Phase::REAR, gate_step.along_m,
          -gate_step.yaw_err_rad, pallet_lidar_forward_m_) &&
        std::abs(step.lateral_m) <= pallet_lateral_tol_m_ &&
        std::abs(step.yaw_err_rad) <= pallet_yaw_tol_rad_) {
        RCLCPP_INFO(logger_,
          "PALLET_REAR_TARGET_CONFIRMED: lidar_gap=%+.3fm target=%.3fm steering_lateral=%+.3fm steering_yaw=%+.2fdeg raw_lateral=%+.3fm raw_yaw=%+.2fdeg",
          gap, target_gap, step.lateral_m, step.yaw_err_rad * 180.0 / M_PI,
          lateral, yaw * 180.0 / M_PI);
        return true;
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "PALLET_GOAL_AXIS_TF_WAIT: %s", ex.what());
    }
  }
  RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000,
    "PALLET_REAR_TRACK: lidar_gap=%+.3fm target_gap=%.3fm error=%+.3fm lateral=%+.3fm yaw=%+.2fdeg",
    gap, target_gap, gap - target_gap, lateral, yaw * 180.0 / M_PI);
  return false;
}

void Controller::startPalletDocking(bool enabled)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  const bool was_pallet = pallet_action_active_;
  pallet_action_active_ = enabled && pallet_axis_enabled_;
  pallet_phase_ = PalletPhase::ALIGN;
  pallet_blocked_since_.reset();
  pallet_collision_retry_used_ = false;
  pallet_collision_retreat_since_.reset();
  pallet_retry_front_after_ = rclcpp::Time(0,0,clock_->get_clock_type());
  pallet_filtered_face_valid_ = false;
  pallet_steering_valid_ = false;
  pallet_steering_front_stamp_ = rclcpp::Time(0,0,clock_->get_clock_type());
  pallet_steering_rear_stamp_ = rclcpp::Time(0,0,clock_->get_clock_type());
  pallet_filtered_rear_valid_ = false;
  pallet_locked_axis_valid_ = false;
  pallet_retreat_target_along_m_ = 0.0;
  pallet_locked_axis_ = geometry_msgs::msg::PoseStamped{};
  pallet_previous_w_valid_ = false;
  pallet_previous_w_ = 0.0;
  // Never reuse a face from a previous pallet/mission.
  {
    std::lock_guard<std::mutex> face_lock(pallet_face_mutex_);
    latest_pallet_face_.reset();
    latest_pallet_rear_.reset();
    latest_pallet_rear_axis_.reset();
    pallet_rear_gate_open_ = false;
    pallet_rear_gate_stamp_ = clock_->now();
    if (was_pallet || pallet_action_active_) publishPalletRearGateLocked();
    pallet_rear_target_gap_m_ = pallet_rear_initial_target_gap_m_;
  }
  if (pallet_action_active_) {
    RCLCPP_INFO(logger_,
      "PALLET_AXIS_BEGIN: EDGE_V2 fixed FRONT heading after latch; bounded exterior recovery; "
      "align_v=%.3f insert_v=%.3f hold_w=%.3f retreat=%.3f alpha=%.2f",
      pallet_align_v_mps_, pallet_insert_v_mps_,
      std::min(pallet_insert_w_max_, pallet_hold_w_max_), pallet_retreat_m_, pallet_measurement_alpha_);
  }
}

Controller::PalletStep Controller::computePalletStep(
  const geometry_msgs::msg::Pose & face_base, PalletPhase phase) const
{
  const double heading = tf2::getYaw(face_base.orientation);
  const double c = std::cos(heading);
  const double sn = std::sin(heading);
  const double along = c * face_base.position.x + sn * face_base.position.y;
  const double lateral = sn * face_base.position.x - c * face_base.position.y;
  const pallet_axis::Config config{
    pallet_standoff_m_, pallet_align_min_face_gap_m_, pallet_retreat_m_,
    pallet_front_edge_m_, pallet_align_v_mps_, pallet_insert_v_mps_, pallet_reverse_v_mps_,
    pallet_align_w_max_, pallet_insert_w_max_,
    pallet_heading_k_, pallet_lateral_k_,
    pallet_lookahead_m_, pallet_entry_lateral_tol_m_, pallet_entry_yaw_tol_rad_,
    pallet_lateral_tol_m_, pallet_hold_heading_k_,
    std::min(pallet_insert_w_max_, pallet_hold_w_max_), pallet_goal_min_v_mps_};
  const auto mode = phase == PalletPhase::ALIGN ? pallet_axis::Phase::ALIGN :
    phase == PalletPhase::RETREAT ? pallet_axis::Phase::RETREAT :
    phase == PalletPhase::INSERT ? pallet_axis::Phase::INSERT : pallet_axis::Phase::REAR;
  const auto control = pallet_axis::front(along, lateral, heading, mode, config);
  PalletStep step{geometry_msgs::msg::Twist(), phase, 0.0, 0.0, 0.0};
  step.along_m = along;
  step.lateral_m = lateral;
  step.yaw_err_rad = -heading;
  step.phase = control.phase == pallet_axis::Phase::ALIGN ? PalletPhase::ALIGN :
    control.phase == pallet_axis::Phase::RETREAT ? PalletPhase::RETREAT :
    control.phase == pallet_axis::Phase::INSERT ? PalletPhase::INSERT : PalletPhase::REAR;
  step.cmd.linear.x = control.v;
  step.cmd.angular.z = control.w;
  return step;
}

geometry_msgs::msg::Pose Controller::faceInSimulatedBase(
  const geometry_msgs::msg::Pose & face_base,
  double rx, double ry, double robot_yaw)
{
  geometry_msgs::msg::Pose result;
  const double dx = face_base.position.x - rx;
  const double dy = face_base.position.y - ry;
  const double c = std::cos(robot_yaw);
  const double s = std::sin(robot_yaw);
  result.position.x = c * dx + s * dy;
  result.position.y = -s * dx + c * dy;
  const double heading = tf2::getYaw(face_base.orientation) - robot_yaw;
  result.orientation.z = std::sin(heading / 2.0);
  result.orientation.w = std::cos(heading / 2.0);
  return result;
}

bool Controller::computeVelocityCommand(
  const geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & cmd, bool is_docking,
  bool backward)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  if (!pallet_action_active_ || !is_docking || backward) {
    cmd = control_law_->calculateRegularVelocity(pose, backward);
    return isTrajectoryCollisionFree(pose, is_docking, backward);
  }

  const PalletPhase before = pallet_phase_;
  const pallet_axis::Config config{
    pallet_standoff_m_, pallet_align_min_face_gap_m_, pallet_retreat_m_,
    pallet_front_edge_m_, pallet_align_v_mps_, pallet_insert_v_mps_, pallet_reverse_v_mps_,
    pallet_align_w_max_, pallet_insert_w_max_,
    pallet_heading_k_, pallet_lateral_k_,
    pallet_lookahead_m_, pallet_entry_lateral_tol_m_, pallet_entry_yaw_tol_rad_,
    pallet_lateral_tol_m_, pallet_hold_heading_k_,
    std::min(pallet_insert_w_max_, pallet_hold_w_max_), pallet_goal_min_v_mps_};
  const auto straightRetreatFits = [&](double along, double lateral, double heading, double d) {
      if (!pallet_axis::finite(along, lateral, heading) || !std::isfinite(d) || d < 0.0 ||
        std::abs(heading) > 0.20 || std::abs(lateral) > 0.04)
      {
        return false;
      }
      const double nose = config.front_edge * std::cos(heading) +
        config.body_half_width * std::abs(std::sin(heading));
      if (along >= nose) return true;
      // The opening only constrains the portion during which the chassis
      // still overlaps its plane. The costmap checks the full retreat.
      const double until_clear = std::min(d, (nose - along) / std::cos(heading));
      return pallet_axis::entryFits(lateral, heading, config) &&
             pallet_axis::entryFits(lateral + until_clear * std::sin(heading), heading, config);
    };
  double gyro_z = 0.0;
  {
    std::lock_guard<std::mutex> imu_lock(pallet_imu_mutex_);
    if (pallet_gyro_valid_ && std::chrono::duration<double>(
        std::chrono::steady_clock::now() - pallet_imu_rx_time_).count() < 0.35) {
      gyro_z = pallet_gyro_z_rad_s_;
    }
  }
  double rear_prediction_remaining_m = 0.0;
  double rear_gap = 0.0, rear_lateral = 0.0, rear_yaw = 0.0;
  bool rear_visible = false;
  double lidar_front_gap = 0.0;
  bool rear_allowed = false;
  geometry_msgs::msg::PoseStamped face_base;
  PalletStep step{geometry_msgs::msg::Twist{}, before, 0.0, 0.0, 0.0};
  cmd = geometry_msgs::msg::Twist{};
  // Freeze the physical front gate for phase/identity. A separate sensor
  // steering line continues to track the same inner edges.
  auto latch_axis = [&]() -> bool {
    try {
      face_base.header.stamp = rclcpp::Time(0);
      pallet_locked_axis_ = tf2_buffer_->transform(
        face_base, fixed_frame_, tf2::durationFromSec(transform_tolerance_));
      pallet_locked_axis_valid_ = true;
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "PALLET_AXIS_LOCK_TF_WAIT: %s", ex.what());
      return false;
    }
  };
  auto begin_recovery = [&]() -> bool {
    if (!pallet_locked_axis_valid_ && !latch_axis()) return false;
    pallet_retreat_target_along_m_ = pallet_axis::retreatTarget(step.along_m, config);
    pallet_phase_ = PalletPhase::RETREAT;
    setPalletRearGate(false);
    pallet_previous_w_valid_ = false;
    pallet_previous_w_ = 0.0;
    cmd = geometry_msgs::msg::Twist{};
    RCLCPP_WARN(logger_, "PALLET_SHORT_RECOVERY: face=%.3fm target=%.3fm lateral=%+.3fm yaw=%+.2fdeg",
      step.along_m, pallet_retreat_target_along_m_, step.lateral_m,
      step.yaw_err_rad * 180.0 / M_PI);
    return true;
  };
  if (!pallet_locked_axis_valid_) {
    std::optional<geometry_msgs::msg::PoseStamped> face_msg;
    {
      std::lock_guard<std::mutex> face_lock(pallet_face_mutex_);
      face_msg = latest_pallet_face_;
    }
    if (pallet_retry_front_after_.nanoseconds() != 0) {
      if ((clock_->now() - pallet_retry_front_after_).seconds() >= 4.0) {
        RCLCPP_WARN(logger_, "PALLET_RETRY_FRONT_TIMEOUT: no fresh matched front after retreat");
        return false;
      }
      if (!face_msg || rclcpp::Time(face_msg->header.stamp, clock_->get_clock_type()) <=
        pallet_retry_front_after_)
      {
        return true;
      }
    }
    if (!face_msg) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "PALLET_AXIS_WAIT_FACE: no Pn face pose");
      return true;
    }
    if (!steeringAxisToBase(false, face_base)) return true;
    if (pallet_retry_front_after_.nanoseconds() != 0) {
      const double age = (clock_->now() - pallet_steering_front_stamp_).seconds();
      if (pallet_steering_front_stamp_ <= pallet_retry_front_after_ || age < 0.0 || age > 0.35) {
        return true;
      }
      pallet_retry_front_after_ = rclcpp::Time(0,0,clock_->get_clock_type());
    }
    // ALIGN always uses the matched FRONT pair only. No rear-axis substitution.
    setPalletRearGate(false);
    step = computePalletStep(face_base.pose, PalletPhase::ALIGN);
    cmd = step.cmd;
    if (step.phase == PalletPhase::RETREAT) {
      if (pallet_collision_retry_used_) return false;
      if (!begin_recovery()) return true;
      // One zero-command tick before changing direction. No server retry.
      return true;
    }
    if (step.phase == PalletPhase::INSERT) {
      // No separate settle/rotate phase. Existing angular cap and slew
      // constrain the transition while forward motion continues.
      if (!latch_axis()) { cmd = geometry_msgs::msg::Twist{}; return true; }
      pallet_phase_ = PalletPhase::INSERT;
      RCLCPP_INFO(logger_, "PALLET_AXIS_LOCKED: frame=%s yaw_fixed=%+.2fdeg lateral=%+.3fm yaw_error=%+.2fdeg face=%.3fm",
        fixed_frame_.c_str(), tf2::getYaw(pallet_locked_axis_.pose.orientation) * 180.0 / M_PI,
        step.lateral_m, step.yaw_err_rad * 180.0 / M_PI, step.along_m);
    }
  }
  if (pallet_locked_axis_valid_) {
    auto locked = pallet_locked_axis_;
    locked.header.stamp = rclcpp::Time(0);
    try {
      face_base = tf2_buffer_->transform(
        locked, base_frame_, tf2::durationFromSec(transform_tolerance_));
    } catch (const tf2::TransformException & ex) {
      cmd = geometry_msgs::msg::Twist{};
      pallet_previous_w_valid_ = false;
      setPalletRearGate(false);
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "PALLET_AXIS_HOLD_TF_WAIT: %s", ex.what());
      return true;
    }
    step = computePalletStep(face_base.pose, pallet_phase_);
    const double heading = -step.yaw_err_rad;
    if (pallet_phase_ == PalletPhase::RETREAT) {
      const auto control = pallet_axis::recover(step.along_m, step.lateral_m, heading,
        pallet_retreat_target_along_m_, config);
      if (pallet_collision_retreat_since_) {
        if (std::chrono::steady_clock::now() - *pallet_collision_retreat_since_ >=
          std::chrono::seconds(12))
        {
          RCLCPP_WARN(logger_, "PALLET_COLLISION_RETREAT_TIMEOUT");
          return false;
        }
        const double remaining = std::max(0.0, pallet_retreat_target_along_m_ - step.along_m);
        if (std::abs(heading) > 0.20 ||
          !straightRetreatFits(step.along_m, step.lateral_m, heading, remaining / std::cos(heading)))
        {
          RCLCPP_WARN(logger_, "PALLET_COLLISION_RETREAT_GEOMETRY_BLOCKED");
          return false;
        }
      }
      cmd.linear.x = control.v;
      cmd.angular.z = pallet_collision_retreat_since_ ? 0.0 : control.w;
      rear_prediction_remaining_m = std::max(0.0, pallet_retreat_target_along_m_ - step.along_m);
      if (control.phase == pallet_axis::Phase::ALIGN) {
        RCLCPP_INFO(logger_, "PALLET_SHORT_RECOVERY_DONE: face=%.3fm lateral=%+.3fm; ALIGN",
          step.along_m, step.lateral_m);
        if (pallet_collision_retreat_since_) {
          pallet_collision_retreat_since_.reset();
          pallet_retry_front_after_ = clock_->now();
        }
        pallet_phase_ = PalletPhase::ALIGN;
        pallet_locked_axis_valid_ = false;
        pallet_steering_valid_ = false;
        pallet_steering_front_stamp_ = rclcpp::Time(0,0,clock_->get_clock_type());
        pallet_previous_w_valid_ = false;
        pallet_previous_w_ = 0.0;
        return true;  // one zero tick before moving forward again
      }
    } else {
      // Gate and retreat geometry remain based on the frozen FRONT plane.
      // Steering uses fresh FRONT geometry until the gate opens, then REAR.
      // No new motion interlock: on missing edge feedback retain the last line.
      // Do not enable REAR when only the chassis nose enters. The LiDAR
      // itself must cross the locked FRONT plane (using the mounting offset).
      lidar_front_gap = pallet_axis::lidarFrontPlaneGap(
        step.along_m, heading, pallet_lidar_forward_m_);
      rear_allowed = pallet_axis::rearAllowed(
        pallet_phase_ == PalletPhase::REAR ? pallet_axis::Phase::REAR : pallet_axis::Phase::INSERT,
        step.along_m, heading, pallet_lidar_forward_m_);
      if (!rear_allowed) setPalletRearGate(false);
      geometry_msgs::msg::PoseStamped steering_base;
      // Use FRONT until crossing, then retain REAR as the phase owner.
      // Gate closure on a transient TF/pose change clears rear measurements,
      // but cannot restart exterior recovery or rotate the latched heading.
      if (steeringAxisToBase(pallet_phase_ == PalletPhase::REAR, steering_base)) {
        const auto steering = computePalletStep(steering_base.pose, pallet_phase_);
        step.lateral_m = steering.lateral_m;
        step.yaw_err_rad = steering.yaw_err_rad;
        step.cmd.angular.z = steering.cmd.angular.z;
      }
      const double steering_heading = -step.yaw_err_rad;
      // Existing short-recovery envelope, evaluated with corrected lateral
      // and heading instead of stale odom. No new tolerance or delay.
      // Once LiDAR has crossed, do not send the robot back to exterior
      // ALIGN on rear feedback. Existing collision handling remains active.
      if (pallet_phase_ == PalletPhase::INSERT && !rear_allowed &&
        pallet_axis::needsRecovery(step.along_m, step.lateral_m, steering_heading, config)) {
        if (pallet_collision_retry_used_) return false;
        if (!begin_recovery()) return true;
        return true;
      }
      setPalletRearGate(rear_allowed);
      if (!rear_allowed) {
        // Before entry, ignore both rear measurements and the external goal
        // for progress. The latter may already be derived from the rear pair.
        // Keep the same LOS steering and insertion speed up to the gate.
        if (pallet_phase_ != PalletPhase::REAR) pallet_phase_ = PalletPhase::INSERT;
        cmd = step.cmd;
        // For collision projection, cover the actual commanded tick/horizon
        // up to the front-plane crossing. Do not stop short at a goal tolerance.
        rear_prediction_remaining_m = std::max(
          std::max(0.0, lidar_front_gap) / std::max(0.01, std::cos(heading)) +
          std::abs(cmd.linear.x) * simulation_time_step_,
          std::abs(cmd.linear.x) * simulation_time_step_);
      } else {
        pallet_phase_ = PalletPhase::REAR;
        rear_visible = rearPlaneMetrics(rear_gap, rear_lateral, rear_yaw);
        if (!rear_visible) {
          // The old pre-entry measurement was discarded. Wait for the first
          // eligible rear pair, rather than guess how far to the lift point.
          cmd = geometry_msgs::msg::Twist{};
          pallet_previous_w_valid_ = false;
          pallet_previous_w_ = 0.0;
          RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
            "PALLET_REAR_WAIT_INSIDE: front_lidar_gap=%+.3fm; waiting for post-entry rear pair",
            lidar_front_gap);
          return true;
        }
        double target_gap;
        {
          std::lock_guard<std::mutex> face_lock(pallet_face_mutex_);
          target_gap = pallet_rear_target_gap_m_;
        }
        const double remaining = rear_gap - target_gap; // unchanged rear-plane goal
        const auto control = pallet_axis::straight(remaining, step.lateral_m, steering_heading,
          pallet_rear_gap_tol_m_, pallet_axis::Phase::REAR, config);
        cmd.linear.x = control.v;
        cmd.angular.z = control.w;
        rear_prediction_remaining_m = std::max(0.0, remaining);
        // Preserve final lift acceptance; fail explicitly if depth is reached but pose is not acceptable. No terminal turn or reverse.
        if (remaining <= pallet_rear_gap_tol_m_ &&
          (remaining < -pallet_rear_gap_tol_m_ || std::abs(step.lateral_m) > pallet_lateral_tol_m_ ||
          std::abs(steering_heading) > pallet_yaw_tol_rad_)) {
          RCLCPP_ERROR(logger_, "PALLET_FINAL_POSE_ERROR: remaining=%+.3fm lateral=%+.3fm yaw=%+.2fdeg",
            remaining, step.lateral_m, steering_heading * 180.0 / M_PI);
          return false;
        }
      }
    }
  }
  const bool inside = step.along_m <= pallet_front_edge_m_;
  lidar_front_gap = pallet_axis::lidarFrontPlaneGap(
    step.along_m, tf2::getYaw(face_base.pose.orientation), pallet_lidar_forward_m_);
  if (before != pallet_phase_) {
    RCLCPP_INFO(logger_, "PALLET_AXIS_TRANSITION: %s -> %s lateral=%+.3fm yaw=%+.2fdeg face=%.3fm",
      before == PalletPhase::ALIGN ? "ALIGN" : before == PalletPhase::RETREAT ? "RETREAT" :
      before == PalletPhase::REAR ? "REAR" : "INSERT",
      pallet_phase_ == PalletPhase::ALIGN ? "ALIGN" : pallet_phase_ == PalletPhase::RETREAT ? "RETREAT" :
      pallet_phase_ == PalletPhase::REAR ? "REAR" : "INSERT",
      step.lateral_m, step.yaw_err_rad * 180.0 / M_PI, step.along_m);
  }
  // One gyro damping term, one angular slew limiter for all motion stages.
  const double angular_limit = pallet_phase_ == PalletPhase::RETREAT ?
    std::min(config.align_w, config.insert_w) : (pallet_locked_axis_valid_ ? config.hold_w : config.align_w);
  const auto now = std::chrono::steady_clock::now();
  const double dt = pallet_previous_w_valid_ ? std::clamp(
    std::chrono::duration<double>(now - pallet_previous_w_time_).count(), 0.005, 0.15) : 0.02;
  const double last_w = pallet_previous_w_valid_ ? pallet_previous_w_ : 0.0;
  const double max_step = pallet_angular_accel_max_ * dt;
  if (pallet_collision_retreat_since_ ||
    (pallet_phase_ == PalletPhase::RETREAT && step.along_m <= pallet_axis::nearEntry(config)) ||
    (std::abs(cmd.linear.x) < 1e-9 && std::abs(cmd.angular.z) < 1e-9)) {
    // No residual angular command at goal or while clearing the narrow entry.
    cmd.angular.z = 0.0;
    pallet_previous_w_ = 0.0;
    pallet_previous_w_valid_ = false;
  } else {
    cmd.angular.z = std::clamp(
      cmd.angular.z - pallet_gyro_damping_k_ * gyro_z, -angular_limit, angular_limit);
    // Limit commanded angular acceleration; suppress instant +w/-w flips
    // without suppressing the lateral tracking feedback itself.
    cmd.angular.z = std::clamp(cmd.angular.z, last_w - max_step, last_w + max_step);
    cmd.angular.z = std::clamp(cmd.angular.z, -angular_limit, angular_limit);
    pallet_previous_w_ = cmd.angular.z;
    pallet_previous_w_valid_ = true;
  }
  pallet_previous_w_time_ = now;

  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000,
    "PALLET_AXIS_CTRL: phase=%s face=%.3fm lateral=%+.3fm yaw_err=%+.2fdeg "
    "v=%+.3f w=%+.3f gyro_z=%+.3f inside=%d rear_gap=%+.3f "
    "rear_lateral=%+.3f rear_yaw=%+.2fdeg remaining=%.3f rear_allowed=%d rear_used=%d lidar_front_gap=%+.3f",
    pallet_phase_ == PalletPhase::ALIGN ? "ALIGN" :
    pallet_phase_ == PalletPhase::RETREAT ? "RETREAT" :
    pallet_phase_ == PalletPhase::REAR ? "REAR" :
    "INSERT",
    step.along_m,
    step.lateral_m, step.yaw_err_rad * 180.0 / M_PI,
    cmd.linear.x, cmd.angular.z, gyro_z, static_cast<int>(inside), rear_gap,
    rear_lateral, rear_yaw * 180.0 / M_PI, rear_prediction_remaining_m,
    static_cast<int>(rear_allowed), static_cast<int>(rear_visible), lidar_front_gap);
  // The bounded withdrawal uses the existing straight odometry control.
  // The front-scan costmap does not distinguish the pallet edges behind it.
  if (pallet_phase_ == PalletPhase::RETREAT && pallet_collision_retreat_since_) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000, "PALLET_COLLISION_RETREAT_ODOM_ONLY: v=%+.3f remaining=%.3fm",
      cmd.linear.x, rear_prediction_remaining_m);
    return true;
  }
  if (isPalletTrajectoryCollisionFree(
      face_base.pose, pose, pallet_phase_, is_docking, cmd, rear_prediction_remaining_m))
  {
    pallet_blocked_since_.reset();
    return true;
  }

  // Both forward phases may be blocked before the LiDAR crosses the mouth.
  // A blocked reverse or a collision after the crossing still ends the action.
  const bool aligning_outside = pallet_phase_ == PalletPhase::ALIGN;
  const bool inserting = pallet_phase_ == PalletPhase::INSERT;
  if ((!aligning_outside && !inserting) || rear_allowed || lidar_front_gap <= 0.0 ||
    cmd.linear.x <= 0.0)
  {
    cmd = geometry_msgs::msg::Twist{};
    return false;
  }

  const double front_age = (clock_->now() - pallet_steering_front_stamp_).seconds();
  if (inserting && step.along_m > pallet_axis::nearEntry(config) &&
    pallet_steering_front_stamp_.nanoseconds() > 0 && front_age >= 0.0 && front_age <= 0.35) {
    auto trial = cmd;
    const double checked_time = std::min(
      projection_time_, rear_prediction_remaining_m / cmd.linear.x);
    const auto corrected_w = pallet_axis::chooseExteriorCorrection(
      step.along_m, step.lateral_m, -step.yaw_err_rad, cmd.linear.x, cmd.angular.z,
      std::max(-angular_limit, last_w - max_step), std::min(angular_limit, last_w + max_step),
      checked_time, config,
      [&](double w) {
        trial.angular.z = w;
        return isPalletTrajectoryCollisionFree(
          face_base.pose, pose, pallet_phase_, is_docking, trial, rear_prediction_remaining_m,
          true);
      });
    if (corrected_w) {
      cmd.angular.z = *corrected_w;
      pallet_previous_w_ = *corrected_w;
      pallet_previous_w_valid_ = true;
      pallet_blocked_since_.reset();
      RCLCPP_INFO_THROTTLE(
        logger_, *clock_, 1000, "PALLET_AXIS_REALIGN_CLEAR: face=%.3fm v=%.3f w=%+.3f",
        step.along_m, cmd.linear.x, cmd.angular.z);
      return true;
    }
  }

  // Hold still before changing direction or accepting a newly clear path.
  cmd = geometry_msgs::msg::Twist{};
  pallet_previous_w_ = 0.0;
  pallet_previous_w_valid_ = false;
  if (!pallet_blocked_since_) {
    pallet_blocked_since_ = now;
  }
  if (now - *pallet_blocked_since_ < std::chrono::seconds(1)) {
    return true;
  }
  // INSERT already owns a frozen axis. ALIGN may latch the current same-pallet
  // front measurement before reversing, provided that measurement is recent.
  const bool verified_axis = pallet_locked_axis_valid_ ||
    (aligning_outside && pallet_steering_valid_ && front_age >= 0.0 && front_age <= 2.0);
  if (!pallet_collision_retry_used_ && verified_axis &&
    std::abs(step.yaw_err_rad) <= 0.20 &&
    straightRetreatFits(step.along_m, step.lateral_m, -step.yaw_err_rad, config.retreat) &&
    begin_recovery())
  {
    pallet_retreat_target_along_m_ = step.along_m + config.retreat * std::cos(step.yaw_err_rad);
    pallet_collision_retry_used_ = true;
    pallet_collision_retreat_since_ = now;
    RCLCPP_WARN(logger_, "PALLET_COLLISION_RETREAT: from=%s face=%.3fm target=%.3fm",
      aligning_outside ? "ALIGN" : "INSERT", step.along_m, pallet_retreat_target_along_m_);
    return true;
  }
  RCLCPP_WARN(
    logger_, "PALLET_INSERT_BLOCKED: phase=%s face=%.3fm lateral=%+.3fm front_age=%.2fs",
    aligning_outside ? "ALIGN" : "INSERT", step.along_m, step.lateral_m, front_age);
  return false;
}

geometry_msgs::msg::Twist Controller::computeRotateToHeadingCommand(
  const double & angular_distance_to_heading,
  const geometry_msgs::msg::Twist & current_velocity,
  const double & dt)
{
  geometry_msgs::msg::Twist cmd_vel;
  const double sign = angular_distance_to_heading > 0.0 ? 1.0 : -1.0;
  const double angular_vel = sign * rotate_to_heading_angular_vel_;
  const double min_feasible_angular_speed =
    current_velocity.angular.z - rotate_to_heading_max_angular_accel_ * dt;
  const double max_feasible_angular_speed =
    current_velocity.angular.z + rotate_to_heading_max_angular_accel_ * dt;
  cmd_vel.angular.z =
    std::clamp(angular_vel, min_feasible_angular_speed, max_feasible_angular_speed);

  // Check if we need to slow down to avoid overshooting
  double max_vel_to_stop =
    std::sqrt(2 * rotate_to_heading_max_angular_accel_ * fabs(angular_distance_to_heading));
  if (fabs(cmd_vel.angular.z) > max_vel_to_stop) {
    cmd_vel.angular.z = sign * max_vel_to_stop;
  }

  return cmd_vel;
}

bool Controller::isTrajectoryCollisionFree(
  const geometry_msgs::msg::Pose & target_pose, bool is_docking, bool backward)
{
  // Visualization of the trajectory
  nav_msgs::msg::Path trajectory;
  trajectory.header.frame_id = base_frame_;
  trajectory.header.stamp = clock_->now();

  // First pose
  geometry_msgs::msg::PoseStamped next_pose;
  next_pose.header.frame_id = base_frame_;
  trajectory.poses.push_back(next_pose);

  // Get the transform from base_frame to fixed_frame
  geometry_msgs::msg::TransformStamped base_to_fixed_transform;
  try {
    base_to_fixed_transform = tf2_buffer_->lookupTransform(
      fixed_frame_, base_frame_, trajectory.header.stamp,
      tf2::durationFromSec(transform_tolerance_));
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(
      logger_, "Could not get transform from %s to %s: %s",
      base_frame_.c_str(), fixed_frame_.c_str(), ex.what());
    return false;
  }

  // Generate path
  double distance = std::numeric_limits<double>::max();
  unsigned int max_iter = static_cast<unsigned int>(ceil(projection_time_ / simulation_time_step_));

  do{
    // Apply velocities to calculate next pose
    next_pose.pose = control_law_->calculateNextPose(
      simulation_time_step_, target_pose, next_pose.pose, backward);

    // Add the pose to the trajectory for visualization
    trajectory.poses.push_back(next_pose);

    // Transform pose from base_frame into fixed_frame
    geometry_msgs::msg::PoseStamped local_pose = next_pose;
    local_pose.header.stamp = trajectory.header.stamp;
    tf2::doTransform(local_pose, local_pose, base_to_fixed_transform);

    // Determine the distance at which to check for collisions
    // Skip the final segment of the trajectory for docking
    // and the initial segment for undocking
    // This avoids false positives when the robot is at the dock
    double dock_collision_distance = is_docking ?
      nav2_util::geometry_utils::euclidean_distance(target_pose, next_pose.pose) :
      std::hypot(next_pose.pose.position.x, next_pose.pose.position.y);

    // If this distance is greater than the dock_collision_threshold, check for collisions
    if (use_collision_detection_ &&
      dock_collision_distance > dock_collision_threshold_ &&
      !collision_checker_->isCollisionFree(nav_2d_utils::poseToPose2D(local_pose.pose)))
    {
      RCLCPP_WARN(
        logger_, "Collision detected at pose: (%.2f, %.2f, %.2f) in frame %s",
        local_pose.pose.position.x, local_pose.pose.position.y, local_pose.pose.position.z,
        local_pose.header.frame_id.c_str());
      trajectory_pub_->publish(trajectory);
      return false;
    }

    // Check if we reach the goal
    distance = nav2_util::geometry_utils::euclidean_distance(target_pose, next_pose.pose);
  }while(distance > 1e-2 && trajectory.poses.size() < max_iter);

  trajectory_pub_->publish(trajectory);

  return true;
}

bool Controller::isPalletTrajectoryCollisionFree(
  const geometry_msgs::msg::Pose & face_base,
  const geometry_msgs::msg::Pose & target_base,
  PalletPhase phase, bool is_docking,
  const geometry_msgs::msg::Twist & initial_cmd, double rear_remaining_m, bool correction_trial)
{
  nav_msgs::msg::Path trajectory;
  trajectory.header.frame_id = base_frame_;
  trajectory.header.stamp = clock_->now();
  geometry_msgs::msg::PoseStamped predicted;
  predicted.header.frame_id = base_frame_;
  predicted.pose.orientation.w = 1.0;
  trajectory.poses.push_back(predicted);

  geometry_msgs::msg::TransformStamped base_to_fixed;
  try {
    base_to_fixed = tf2_buffer_->lookupTransform(
      fixed_frame_, base_frame_, rclcpp::Time(0),
      tf2::durationFromSec(transform_tolerance_));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(logger_, "PALLET_AXIS trajectory TF unavailable: %s", ex.what());
    return false;
  }

  const unsigned int max_iter = static_cast<unsigned int>(
    std::ceil(projection_time_ / simulation_time_step_));
  double px = 0.0;
  double py = 0.0;
  double yaw = 0.0;
  PalletPhase predicted_phase = phase;
  for (unsigned int i = 0; i < max_iter; ++i) {
    double v = 0.0;
    double w = 0.0;
    if (phase == PalletPhase::INSERT || phase == PalletPhase::REAR || phase == PalletPhase::RETREAT) {
      // Project the actual signed command, including the bounded short reverse.
      if (std::hypot(px, py) >= rear_remaining_m ||
        (std::abs(initial_cmd.linear.x) < 1e-9 && std::abs(initial_cmd.angular.z) < 1e-9)) {
        break;
      }
      v = initial_cmd.linear.x;
      w = initial_cmd.angular.z;
      v = std::copysign(std::min(std::abs(v), std::max(0.0, rear_remaining_m -
          std::hypot(px, py)) / simulation_time_step_), v);
    } else if (predicted_phase == PalletPhase::INSERT || predicted_phase == PalletPhase::REAR) {
      // An ALIGN prediction that reaches the entry tolerances becomes straight.
      v = pallet_insert_v_mps_;
      w = 0.0;
    } else {
      const auto simulated_face = faceInSimulatedBase(face_base, px, py, yaw);
      const auto simulated = computePalletStep(simulated_face, predicted_phase);
      if (i > 0 && simulated.phase == PalletPhase::RETREAT) break;
      predicted_phase = simulated.phase;
      v = i == 0 ? initial_cmd.linear.x : simulated.cmd.linear.x;
      w = i == 0 ? initial_cmd.angular.z : simulated.cmd.angular.z;
    }
    const double dt = simulation_time_step_;
    // Same unicycle command as published to ESP32, propagated at 0.1 s steps.
    const double mid = yaw + 0.5 * w * dt;
    px += v * std::cos(mid) * dt;
    py += v * std::sin(mid) * dt;
    yaw += w * dt;
    predicted.pose.position.x = px;
    predicted.pose.position.y = py;
    predicted.pose.orientation.z = std::sin(yaw / 2.0);
    predicted.pose.orientation.w = std::cos(yaw / 2.0);
    trajectory.poses.push_back(predicted);

    geometry_msgs::msg::PoseStamped in_fixed = predicted;
    in_fixed.header.stamp = trajectory.header.stamp;
    tf2::doTransform(in_fixed, in_fixed, base_to_fixed);
    const double target_distance = std::hypot(
      target_base.position.x - px, target_base.position.y - py);
    if (use_collision_detection_ &&
      (!is_docking || correction_trial || target_distance > dock_collision_threshold_) &&
      !collision_checker_->isCollisionFree(nav_2d_utils::poseToPose2D(in_fixed.pose)))
    {
      if (!correction_trial) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 500,
          "PALLET_AXIS collision predicted at (%.3f, %.3f) after %.2fs "
          "v=%+.3f w=%+.3f target_distance=%.3fm",
          in_fixed.pose.position.x, in_fixed.pose.position.y, (i + 1) * dt, v, w, target_distance);
        trajectory_pub_->publish(trajectory);
      }
      return false;
    }
    if (phase == PalletPhase::ALIGN && target_distance <= 0.01) {
      break;
    }
  }
  if (!correction_trial) {
    trajectory_pub_->publish(trajectory);
  }
  return true;
}

void Controller::configureCollisionChecker(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  std::string costmap_topic, std::string footprint_topic, double transform_tolerance)
{
  costmap_sub_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);
  footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
    node, footprint_topic, *tf2_buffer_, base_frame_, transform_tolerance);
  collision_checker_ = std::make_shared<nav2_costmap_2d::CostmapTopicCollisionChecker>(
    *costmap_sub_, *footprint_sub_, node->get_name());
}

rcl_interfaces::msg::SetParametersResult
Controller::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);

  rcl_interfaces::msg::SetParametersResult result;
  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) {
      if (name == "controller.k_phi") {
        k_phi_ = parameter.as_double();
      } else if (name == "controller.k_delta") {
        k_delta_ = parameter.as_double();
      } else if (name == "controller.beta") {
        beta_ = parameter.as_double();
      } else if (name == "controller.lambda") {
        lambda_ = parameter.as_double();
      } else if (name == "controller.v_linear_min") {
        v_linear_min_ = parameter.as_double();
      } else if (name == "controller.v_linear_max") {
        v_linear_max_ = parameter.as_double();
      } else if (name == "controller.v_angular_max") {
        v_angular_max_ = parameter.as_double();
      } else if (name == "controller.slowdown_radius") {
        slowdown_radius_ = parameter.as_double();
      } else if (name == "controller.rotate_to_heading_angular_vel") {
        rotate_to_heading_angular_vel_ = parameter.as_double();
      } else if (name == "controller.rotate_to_heading_max_angular_accel") {
        rotate_to_heading_max_angular_accel_ = parameter.as_double();
      } else if (name == "controller.projection_time") {
        projection_time_ = parameter.as_double();
      } else if (name == "controller.simulation_time_step") {
        simulation_time_step_ = parameter.as_double();
      } else if (name == "controller.dock_collision_threshold") {
        dock_collision_threshold_ = parameter.as_double();
      }

      // Update the smooth control law with the new params
      control_law_->setCurvatureConstants(k_phi_, k_delta_, beta_, lambda_);
      control_law_->setSlowdownRadius(slowdown_radius_);
      control_law_->setSpeedLimit(v_linear_min_, v_linear_max_, v_angular_max_);
    }
  }

  result.successful = true;
  return result;
}

}  // namespace opennav_docking
