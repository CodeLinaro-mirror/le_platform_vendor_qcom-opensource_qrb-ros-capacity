// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__EMERGENCY_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__EMERGENCY_CONTROLLER_HPP_

#include "qti_amr_robot_base/emergency_manager.hpp"
#include "qti_amr_ros2_control_interfaces/msg/emergency_event.hpp"
#include "qti_amr_ros2_control_interfaces/srv/emergency_cmd.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class EmergencyController
{
public:
  explicit EmergencyController(rclcpp::Node::SharedPtr node);

  void run();

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Publisher<qti_amr_ros2_control_interfaces::msg::EmergencyEvent>::SharedPtr
      emergency_event_pub_;
  rclcpp::Service<qti_amr_ros2_control_interfaces::srv::EmergencyCmd>::SharedPtr
      emergency_cmd_server_;

  void publish_emergency_event(const robot_base::EmergencyEvent& event);
  void emergency_avoidance_cmd_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<qti_amr_ros2_control_interfaces::srv::EmergencyCmd::Request> request,
      std::shared_ptr<qti_amr_ros2_control_interfaces::srv::EmergencyCmd::Response> response);
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__EMERGENCY_CONTROLLER_HPP_
