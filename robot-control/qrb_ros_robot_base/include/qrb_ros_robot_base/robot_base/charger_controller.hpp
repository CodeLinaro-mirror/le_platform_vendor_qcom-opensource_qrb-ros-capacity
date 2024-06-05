// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__CHARGER_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__CHARGER_CONTROLLER_HPP_

#include "qti_amr_robot_base/charger_manager.hpp"
#include "qti_amr_ros2_control_interfaces/msg/charger_cmd.hpp"
#include "qti_amr_ros2_control_interfaces/msg/get_battery_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class ChargerController
{
public:
  explicit ChargerController(rclcpp::Node::SharedPtr node);
  void run();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Subscription<qti_amr_ros2_control_interfaces::msg::GetBatteryState>::SharedPtr
      get_battery_sub_;
  rclcpp::Subscription<qti_amr_ros2_control_interfaces::msg::ChargerCmd>::SharedPtr charge_cmd_sub_;

  void publish_battery(const robot_base::PowerState& state);
  void get_battery_state_callback(
      const qti_amr_ros2_control_interfaces::msg::GetBatteryState::SharedPtr msg);
  void charge_cmd_callback(const qti_amr_ros2_control_interfaces::msg::ChargerCmd::SharedPtr cmd);
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__CHARGER_CONTROLLER_HPP_
