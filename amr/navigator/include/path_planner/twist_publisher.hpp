/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_TWIST_PUBLISHER_HPP_
#define NAVIGATOR_TWIST_PUBLISHER_HPP_

#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace navigator
{
/**
 * @class navigator::TwistPublisher
 * @desc Publish twist data to the RobotController
 * data
 */
class TwistPublisher : public rclcpp::Node
{
public:
  /**
   * @desc A constructor for navigator::TwistPublisher
   */
  TwistPublisher(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  /**
   * @desc A destructor for navigator::TwistPublisher class
   */
  ~TwistPublisher();

  /**
   * @desc Send the velocity data to robot
   * @param twist velocity in free space broken into its linear and angular parts
   */
  void send_velocity(geometry_msgs::msg::Twist& velocity);

private:
  /**
   * @desc Initialize publisher
   */
  void init_publisher();

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Logger logger_{ rclcpp::get_logger("twist_publisher") };
};
}  // namespace navigator
#endif  // NAVIGATOR_TWIST_PUBLISHER_HPP_
