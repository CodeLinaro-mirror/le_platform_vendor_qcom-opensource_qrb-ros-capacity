// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__CLIENT_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__CLIENT_CONTROLLER_HPP_

#include "qti_amr_robot_base/client_manager.hpp"
#include "qti_amr_ros2_control_interfaces/srv/get_control_mode.hpp"
#include "qti_amr_ros2_control_interfaces/srv/set_control_mode.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class ClientController
{
public:
  explicit ClientController(rclcpp::Node::SharedPtr node);

  void run();

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Service<qti_amr_ros2_control_interfaces::srv::GetControlMode>::SharedPtr
      get_control_mode_server_;
  rclcpp::Service<qti_amr_ros2_control_interfaces::srv::SetControlMode>::SharedPtr
      set_control_mode_server_;

  void get_control_mode_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<qti_amr_ros2_control_interfaces::srv::GetControlMode::Request> request,
      std::shared_ptr<qti_amr_ros2_control_interfaces::srv::GetControlMode::Response> response);
  void set_control_mode_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<qti_amr_ros2_control_interfaces::srv::SetControlMode::Request> request,
      std::shared_ptr<qti_amr_ros2_control_interfaces::srv::SetControlMode::Response> response);
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__CLIENT_CONTROLLER_HPP_