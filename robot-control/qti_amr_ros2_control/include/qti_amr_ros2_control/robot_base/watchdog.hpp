// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__WATCHDOG_HPP_
#define ROS2_CONTROL__ROBOT_BASE__WATCHDOG_HPP_

#include "qti_amr_robot_base/watchdog.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class Watchdog
{
public:
  explicit Watchdog(rclcpp::Node::SharedPtr node);

  bool reset_robot_base();
  bool shutdown_robot_base();
  void start_watch();

private:
  void watchdog_timer_callback();

  rclcpp::Node::SharedPtr node_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__WATCHDOG_HPP_
