// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__MOTION_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__MOTION_CONTROLLER_HPP_

#include "nav_msgs/msg/odometry.hpp"
#include "qti_amr_ros2_control_interfaces/msg/stop.hpp"
#include "qti_amr_ros2_control_interfaces/srv/forward.hpp"
#include "qti_amr_ros2_control_interfaces/srv/rotate.hpp"
#include "qti_amr_ros2_control_interfaces/srv/set_motion_mode.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class MotionController
{
public:
  explicit MotionController(rclcpp::Node::SharedPtr node);

  void run();
  void stop();

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Service<qti_amr_ros2_control_interfaces::srv::SetMotionMode>::SharedPtr set_mode_server_;
  rclcpp::Service<qti_amr_ros2_control_interfaces::srv::Forward>::SharedPtr forward_server_;
  rclcpp::Service<qti_amr_ros2_control_interfaces::srv::Rotate>::SharedPtr rotate_server_;

  rclcpp::Subscription<qti_amr_ros2_control_interfaces::msg::Stop>::SharedPtr stop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr speed_sub_;

  void set_mode_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<qti_amr_ros2_control_interfaces::srv::SetMotionMode::Request> request,
      std::shared_ptr<qti_amr_ros2_control_interfaces::srv::SetMotionMode::Response> response);

  void speed_cmd_callback(const geometry_msgs::msg::Twist::SharedPtr speed);
  void forward_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<qti_amr_ros2_control_interfaces::srv::Forward::Request> request,
      std::shared_ptr<qti_amr_ros2_control_interfaces::srv::Forward::Response> response);
  void rotate_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<qti_amr_ros2_control_interfaces::srv::Rotate::Request> request,
      std::shared_ptr<qti_amr_ros2_control_interfaces::srv::Rotate::Response> response);
  void stop_callback(const qti_amr_ros2_control_interfaces::msg::Stop::SharedPtr stop);
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__MOTION_CONTROLLER_HPP_
