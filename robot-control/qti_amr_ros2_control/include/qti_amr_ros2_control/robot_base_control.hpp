// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE_CONTROL_HPP_
#define ROS2_CONTROL__ROBOT_BASE_CONTROL_HPP_

#include "qti_amr_ros2_control/robot_base/charger_controller.hpp"
#include "qti_amr_ros2_control/robot_base/client_controller.hpp"
#include "qti_amr_ros2_control/robot_base/emergency_controller.hpp"
#include "qti_amr_ros2_control/robot_base/exception_controller.hpp"
#include "qti_amr_ros2_control/robot_base/motion_controller.hpp"
#include "qti_amr_ros2_control/robot_base/odom_controller.hpp"
#include "qti_amr_ros2_control/robot_base/parameter_controller.hpp"
#include "qti_amr_ros2_control/robot_base/sensor_controller.hpp"
#include "qti_amr_ros2_control/robot_base/time_controller.hpp"
#include "qti_amr_ros2_control/robot_base/watchdog.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class RobotBaseControlComponent : public rclcpp::Node
{
public:
  explicit RobotBaseControlComponent(const rclcpp::NodeOptions& options);
  void run();
  void shutdown();

private:
  std::shared_ptr<ParameterController> parameter_ctl_;
  std::shared_ptr<TimeController> time_ctl_;
  std::shared_ptr<ClientController> client_ctl_;
  std::shared_ptr<MotionController> motion_ctl_;
  std::shared_ptr<OdomController> odom_ctl_;
  std::shared_ptr<SensorController> sensor_ctl_;
  std::shared_ptr<ChargerController> charger_ctl_;
  std::shared_ptr<EmergencyController> emergency_ctl_;
  std::shared_ptr<ExceptionController> exception_ctl_;
  std::shared_ptr<Watchdog> watchdog_;
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE_CONTROL_HPP_
