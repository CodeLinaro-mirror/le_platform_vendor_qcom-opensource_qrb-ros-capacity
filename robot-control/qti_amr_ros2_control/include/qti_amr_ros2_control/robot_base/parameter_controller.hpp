// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__PARAMETER_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__PARAMETER_CONTROLLER_HPP_

#include "qti_amr_robot_base/parameter_manager.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class ParameterController
{
public:
  explicit ParameterController(rclcpp::Node::SharedPtr node);
  void load_parameters();
  bool download_parameters();

private:
  rclcpp::Node::SharedPtr node_;

  robot_base::CarParameter car_param_;
  robot_base::MotionParameter motion_param_;
  robot_base::SensorParameter sensor_param_;
  robot_base::ScaleParameter scale_param_;
  robot_base::RemoteControllerParameter rc_param_;
  robot_base::ObstacleAvoidanceParameter oba_param_;
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__PARAMETER_CONTROLLER_HPP_