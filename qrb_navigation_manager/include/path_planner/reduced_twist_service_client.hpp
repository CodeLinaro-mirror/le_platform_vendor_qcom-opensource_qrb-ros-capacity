/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_REDUCED_TWIST_SERVICE_CLIENT
#define NAVIGATION_MANAGER_REDUCED_TWIST_SERVICE_CLIENT

#include <condition_variable>
#include <mutex>

#include "qrb_ros_navigation_msgs/srv/reduced_twist.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "common/common.hpp"

#define SERVICE_RESPONSE_TIMEOUT 10
#define ENABLE_POSITION_MODE false
#define ANGULAR_VELOCITY 0.25 // the min angular velocity for arm
#define LINEAR_VELOCITY 0.1   // the min linear velocity

namespace qrb {
namespace navigation_manager {
typedef std::function<void(geometry_msgs::msg::Twist &velocity)>
    publish_twist_func_t;
typedef std::function<void(point_2d &p)> get_current_point_func_t;
typedef std::function<void(geometry_msgs::msg::Twist& velocity, uint32_t duration)>
    publish_uninterruptable_twist_func_t;

class ReducedTwistServiceClient {
private:
  std::mutex mtx_;
  std::condition_variable cv_;
  bool arrive_target_angle_;
  bool position_mode_;
  bool adjust_angle_flag_;
  bool adjust_linear_odom_flag_;
  double target_angle_;
  double last_delta_;
  point_2d target_point_;
  std::mutex point_mtx_;
  point_2d current_point_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Logger logger_{rclcpp::get_logger("reduced_twist_service_client")};

  void send_request(
      qrb_ros_navigation_msgs::srv::ReducedTwist::Request::SharedPtr request);
  bool adjust_angle_for_position_mode(double adjusted_angle);
  bool adjust_angle_for_speed_mode(double adjusted_angle, double target_angle);
  bool change_mode_for_position_mode(int mode);
  bool change_mode_for_speed_mode(int mode);
  bool adjust_linear_odom_for_position_mode(double adjusted_linear_odom);
  bool adjust_linear_odom_for_speed_mode(double adjusted_linear_odom,
                                         point_2d &target_point);
  bool arrive_target_angle_scope(point_2d &current_point);
  bool arrive_target_linear_odom_scope(point_2d &current_point);
  bool exceed_target_angle(point_2d &current_point);
  void get_current_point(point_2d &current_point);
  void get_current_point2(point_2d &current_point);
  void acquire_point_lock();
  void release_point_lock();
  bool finish_angle_adjustment(uint32_t timeout);

protected:
  publish_uninterruptable_twist_func_t publish_uninterruptable_twist_cb_;
  publish_twist_func_t publish_twist_cb_;
  get_current_point_func_t get_current_point_cb_;

public:
  void register_publish_uninterruptable_twist_callback(publish_uninterruptable_twist_func_t cb);
  void register_publish_twist_callback(publish_twist_func_t cb);
  void register_get_current_point_callback(get_current_point_func_t cb);
  void update_current_point(point_2d &current_point);
  bool change_mode(int mode);
  bool adjust_angle(double adjusted_angle, double target_angle);
  bool adjust_angle(double adjusted_angle);
  bool adjust_linear_odom(double adjusted_linear_odom, point_2d &target_point);
  bool adjust_linear_odom(double adjusted_linear_odom);
  void send_velocity(geometry_msgs::msg::Twist &velocity);
  void send_uninterruptable_velocity(
       geometry_msgs::msg::Twist& velocity, uint32_t duration);
  void retreat(double dist);
  explicit ReducedTwistServiceClient();
  ~ReducedTwistServiceClient();
};

} // namespace navigation_manager
} // namespace qrb
#endif
