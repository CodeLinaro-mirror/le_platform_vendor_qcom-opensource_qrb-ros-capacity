// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__EXCEPTION_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__EXCEPTION_CONTROLLER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "qti_amr_ros2_control_interfaces/msg/exception.hpp"

#include "qti_amr_robot_base/exception.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class ExceptionController
{
public:
  explicit ExceptionController(rclcpp::Node::SharedPtr node);
  void run();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::Publisher<qti_amr_ros2_control_interfaces::msg::Exception>::SharedPtr exception_pub_;
  void publish_exception(const robot_base::Exception& exception);
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__EXCEPTION_CONTROLLER_HPP_
