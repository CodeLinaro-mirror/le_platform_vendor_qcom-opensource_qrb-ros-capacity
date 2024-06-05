// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_CONTROL__ROBOT_BASE__SENSOR_CONTROLLER_HPP_
#define ROS2_CONTROL__ROBOT_BASE__SENSOR_CONTROLLER_HPP_

#include "qti_amr_robot_base/sensor_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
class SensorController
{
public:
  explicit SensorController(rclcpp::Node::SharedPtr node);

  void run();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  void publish_imu(const robot_base::IMU& imu);
};

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

#endif  // ROS2_CONTROL__ROBOT_BASE__SENSOR_CONTROLLER_HPP_
