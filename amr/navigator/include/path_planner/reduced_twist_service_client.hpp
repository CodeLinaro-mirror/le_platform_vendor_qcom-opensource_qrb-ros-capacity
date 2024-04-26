/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_REDUCED_TWIST_SERVICE_CLIENT
#define NAVIGATOR_REDUCED_TWIST_SERVICE_CLIENT

#include <condition_variable>
#include <mutex>

#include "navigator_interfaces/srv/reduced_twist.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "common/common.hpp"

#define SERVICE_RESPONSE_TIMEOUT 10
#define ENABLE_POSITION_MODE false
#define ANGULAR_VELOCITY 0.19   //the min angular velocity for arm
#define LINEAR_VELOCITY 0.1   //the min linear velocity

namespace navigator
{
class ReducedTwistServiceClient : public rclcpp::Node
{
private:
  rclcpp::Client<navigator_interfaces::srv::ReducedTwist>::SharedPtr client_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  std::mutex mtx_;
  std::condition_variable cv_;
  bool execute_resulte_;
  bool position_mode_;
  bool adjust_angle_flag_;
  bool adjust_linear_odom_flag_;
  double target_angle_;
  double last_delta_;
  point_2d target_point_;
  std::mutex point_mtx_;
  point_2d current_point_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Logger logger_{ rclcpp::get_logger("reduced_twist_service_client") };

  void send_request(
    navigator_interfaces::srv::ReducedTwist::Request::SharedPtr request);
  bool adjust_angle_for_position_mode(double adjusted_angle);
  bool adjust_angle_for_speed_mode(double adjusted_angle, double target_angle);
  bool change_mode_for_position_mode(int mode);
  bool change_mode_for_speed_mode(int mode);
  bool adjust_linear_odom_for_position_mode(double adjusted_linear_odom);
  bool adjust_linear_odom_for_speed_mode(
        double adjusted_linear_odom, point_2d& target_point);
  bool arrive_target_angle_scope(point_2d& current_point);
  bool arrive_target_linear_odom_scope(point_2d& current_point);
  bool exceed_target_angle(point_2d& current_point);
  void get_current_point(point_2d& current_point);
  void acquire_point_lock();
  void release_point_lock();

public:
  void update_current_point(point_2d& current_point);
  bool change_mode(int mode);
  bool adjust_angle(double adjusted_angle, double target_angle);
  bool adjust_angle(double adjusted_angle);
  bool adjust_linear_odom(double adjusted_linear_odom, point_2d& target_point);
  bool adjust_linear_odom(double adjusted_linear_odom);
  void send_velocity(geometry_msgs::msg::Twist& velocity);
  explicit ReducedTwistServiceClient(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~ReducedTwistServiceClient();
};

}//namespace navigator
#endif
