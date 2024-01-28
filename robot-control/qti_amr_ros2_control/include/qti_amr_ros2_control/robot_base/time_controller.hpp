// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__TIME_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__TIME_CONTROLLER_HPP_

#include "qti_amr_robot_base/time_manager.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class TimeController
{
public:
  explicit TimeController(rclcpp::Node::SharedPtr node);

  void keep_time_sync();

private:
  void sync_time_if_need();

  rclcpp::Node::SharedPtr node_;
  rclcpp::TimerBase::SharedPtr time_sync_timer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__TIME_CONTROLLER_HPP_
