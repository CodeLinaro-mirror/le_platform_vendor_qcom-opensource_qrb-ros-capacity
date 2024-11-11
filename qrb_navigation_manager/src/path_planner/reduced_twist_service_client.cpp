/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/reduced_twist_service_client.hpp"

#include <chrono>
#include <functional>
#include <iostream>
#include <memory>
#include "unistd.h"

using namespace std::chrono_literals;

namespace qrb {
namespace navigation_manager {

ReducedTwistServiceClient::ReducedTwistServiceClient() {
  arrive_target_angle_ = false;
  adjust_angle_flag_ = false;
  adjust_linear_odom_flag_ = false;
}

ReducedTwistServiceClient::~ReducedTwistServiceClient() {}

void ReducedTwistServiceClient::register_publish_twist_callback(
    publish_twist_func_t cb) {
  publish_twist_cb_ = cb;
}

void ReducedTwistServiceClient::register_publish_uninterruptable_twist_callback(
  publish_uninterruptable_twist_func_t cb)
{
  publish_uninterruptable_twist_cb_ = cb;
}

void ReducedTwistServiceClient::register_get_current_point_callback(
    get_current_point_func_t cb) {
  RCLCPP_INFO(logger_, "register_get_current_point_callback");
  get_current_point_cb_ = cb;
}

void ReducedTwistServiceClient::retreat(double dist) {
  point_2d start;
  get_current_point2(start);
  uint32_t duration = uint32_t(fabs(dist / LINEAR_VELOCITY) * 1000); //ms

  geometry_msgs::msg::Twist twist;
  twist.linear.x = -LINEAR_VELOCITY;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_uninterruptable_velocity(twist, duration);

  point_2d end;
  get_current_point2(end);
  double delta_x = start.x - end.x;
  double delta_y = start.y - end.y;
  double move_dist = hypot(delta_x, delta_y);
  RCLCPP_INFO(
      logger_,
      "adjust linear odom: %.2f from(%.2f,%.2f,%.2f) to(%.2f,%.2f,%.2f))",
      move_dist, start.x, start.y, start.angle, end.x, end.y, end.angle);
}

void ReducedTwistServiceClient::update_current_point(point_2d &current_point) {
  acquire_point_lock();
  current_point_.x = current_point.x;
  current_point_.y = current_point.y;
  current_point_.angle = current_point.angle;
  release_point_lock();

  if (ENABLE_POSITION_MODE) {
    RCLCPP_INFO(logger_, "Ignore current point update for position mode");
    return;
  }

  if (arrive_target_angle_scope(current_point)) {
    RCLCPP_INFO(logger_, "Arrive angle adjustment");
    arrive_target_angle_ = true;
  }

  if (exceed_target_angle(current_point)) {
    RCLCPP_INFO(logger_, "Exceed angle adjustment");
    arrive_target_angle_ = true;
  }

  if (arrive_target_linear_odom_scope(current_point)) {
    RCLCPP_INFO(logger_, "Arrive linear odom adjustment");
    cv_.notify_one();
  }
}

void ReducedTwistServiceClient::get_current_point(point_2d &current_point) {
  acquire_point_lock();
  current_point.x = current_point_.x;
  current_point.y = current_point_.y;
  current_point.angle = current_point_.angle;
  release_point_lock();
}

void ReducedTwistServiceClient::acquire_point_lock() { point_mtx_.lock(); }

void ReducedTwistServiceClient::release_point_lock() { point_mtx_.unlock(); }

bool ReducedTwistServiceClient::adjust_angle(double adjusted_angle,
                                             double target_angle) {
  if (ENABLE_POSITION_MODE) {
    return adjust_angle_for_position_mode(adjusted_angle);
  } else {
    return adjust_angle_for_speed_mode(adjusted_angle, target_angle);
  }
}

bool ReducedTwistServiceClient::adjust_angle(double adjusted_angle) {
  if (ENABLE_POSITION_MODE) {
    return adjust_angle_for_position_mode(adjusted_angle);
  }
  return false;
}

bool ReducedTwistServiceClient::adjust_angle_for_position_mode(
    double adjusted_angle) {
  RCLCPP_INFO(logger_, "adjust angle %f on position mode", adjusted_angle);
  return true;
}

bool ReducedTwistServiceClient::adjust_angle_for_speed_mode(
    double adjusted_angle, double target_angle) {
  RCLCPP_INFO(logger_, "adjust angle %f on speed mode", adjusted_angle);
  last_delta_ = 0;
  arrive_target_angle_ = false;
  adjust_angle_flag_ = true;
  target_angle_ = target_angle;

  point_2d start_point;
  get_current_point2(start_point);

  geometry_msgs::msg::Twist twist;
  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  if (adjusted_angle > 0) {
    twist.angular.z = ANGULAR_VELOCITY;
  } else if (adjusted_angle < 0) {
    twist.angular.z = -ANGULAR_VELOCITY;
  } else {
    RCLCPP_WARN(logger_,
                "Ignore angle adjustment due to adjusted_angle is zero");
    return false;
  }

  send_velocity(twist);

  auto start_time = steady_clock_.now();
  // real velocity is smaller, so add the adjustment duration, uint is ms
  uint32_t adjustment_duration =
      uint32_t(fabs(adjusted_angle / ANGULAR_VELOCITY) * 1000) * 2;

  bool timeout = finish_angle_adjustment(adjustment_duration);
  if (timeout) {
    point_2d end_point;
    get_current_point2(end_point);
    double real_adjust_angle = end_point.angle - start_point.angle;
    RCLCPP_ERROR(logger_,
                 "Complete angle adjustment after %d ms, set adjustment "
                 "angle=%.2f, real adjustment "
                 "angle=%.2f",
                 adjustment_duration, adjusted_angle, real_adjust_angle);
  } else {
    auto duration = steady_clock_.now() - start_time;
    point_2d end_point;
    get_current_point2(end_point);
    double real_adjust_angle = end_point.angle - start_point.angle;
    RCLCPP_INFO(logger_,
                "Complete angle adjustment after arriving scope, "
                "duration=%.2f s,adjustment duration=%.2f s,set adjustment "
                "angle=%.2f,real adjustment "
                "angle=%.2f",
                duration.seconds(), fabs(adjusted_angle / 0.1), adjusted_angle,
                real_adjust_angle);
  }

  adjust_angle_flag_ = false;
  target_angle_ = 0;

  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_velocity(twist);

  return true;
}

bool ReducedTwistServiceClient::change_mode(
    int mode) // 1: position, 2: velocity
{
  if (ENABLE_POSITION_MODE) {
    return change_mode_for_position_mode(mode);
  } else {
    return change_mode_for_speed_mode(mode);
  }
}

bool ReducedTwistServiceClient::change_mode_for_position_mode(int mode) {
  RCLCPP_INFO(logger_, "change mode: %d", mode);
  return true;
}

bool ReducedTwistServiceClient::change_mode_for_speed_mode(int mode) {
  RCLCPP_INFO(logger_, "change mode: %d", mode);
  position_mode_ = mode;
  return true;
}

bool ReducedTwistServiceClient::adjust_linear_odom(
    double adjusted_linear_odom) {
  if (ENABLE_POSITION_MODE) {
    return adjust_linear_odom_for_position_mode(adjusted_linear_odom);
  }
  return false;
}

bool ReducedTwistServiceClient::adjust_linear_odom(double adjusted_linear_odom,
                                                   point_2d &target_point) {
  if (ENABLE_POSITION_MODE) {
    return adjust_linear_odom_for_position_mode(adjusted_linear_odom);
  } else {
    return adjust_linear_odom_for_speed_mode(adjusted_linear_odom,
                                             target_point);
  }
}

bool ReducedTwistServiceClient::adjust_linear_odom_for_position_mode(
    double adjusted_linear_odom) {
  RCLCPP_INFO(logger_, "adjust linear odom: %f", adjusted_linear_odom);
  return true;
}

bool ReducedTwistServiceClient::adjust_linear_odom_for_speed_mode(
    double adjusted_linear_odom, point_2d &target_point) {
  RCLCPP_INFO(logger_, "adjust linear odom: %f to target point(%.2f,%.2f,%.2f)",
              adjusted_linear_odom, target_point.x, target_point.y,
              target_point.angle);
  adjust_linear_odom_flag_ = true;
  target_point_ = target_point;

  geometry_msgs::msg::Twist twist;
  if (adjusted_linear_odom > 0) {
    twist.linear.x = LINEAR_VELOCITY;
  } else if (adjusted_linear_odom < 0) {
    twist.linear.x = -LINEAR_VELOCITY;
  } else {
    RCLCPP_WARN(logger_,
                "Ignore linear odom adjustment due to adjusted_angle is zero");
    return false;
  }
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_velocity(twist);

  auto start_time = steady_clock_.now();
  uint32_t adjustment_duration =
      uint32_t(fabs(adjusted_linear_odom / LINEAR_VELOCITY) * 1000);

  std::unique_lock<std::mutex> lck(mtx_);
  std::cv_status timeout =
      cv_.wait_for(lck, std::chrono::milliseconds(adjustment_duration));
  if (timeout == std::cv_status::timeout) {
    RCLCPP_ERROR(logger_, "Complete linear odom adjustment after %d ms",
                 adjustment_duration);
  } else {
    auto duration = steady_clock_.now() - start_time;
    RCLCPP_INFO(logger_,
                "Complete linear odom adjustment after arriving "
                "scope,duration=%f,adjustment "
                "duration=%f",
                duration, fabs(adjusted_linear_odom / 0.1));
  }

  adjust_linear_odom_flag_ = false;

  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_velocity(twist);

  return true;
}

void ReducedTwistServiceClient::send_velocity(
    geometry_msgs::msg::Twist &velocity) {
  RCLCPP_INFO(logger_, "send velocity(%.2f, %.2f, %.2f) to robot",
              velocity.linear.x, velocity.linear.y, velocity.angular.z);
  if (publish_twist_cb_ != nullptr) {
    publish_twist_cb_(velocity);
  } else {
    RCLCPP_ERROR(logger_, "publish_twist_cb_ is nullptr");
  }
}

void ReducedTwistServiceClient::send_uninterruptable_velocity(
  geometry_msgs::msg::Twist& velocity, uint32_t duration)
{
  RCLCPP_INFO(logger_, "send uninterruptable velocity(%.2f, %.2f, %.2f) to robot, duration=%d",
    velocity.linear.x, velocity.linear.y, velocity.angular.z, duration);
  if (publish_uninterruptable_twist_cb_ != nullptr) {
    publish_uninterruptable_twist_cb_(velocity, duration);
  } else {
    RCLCPP_ERROR(logger_, "publish_uninterruptable_twist_cb_ is nullptr");
  }
}

bool ReducedTwistServiceClient::arrive_target_angle_scope(
    point_2d &current_point) {
  if (!adjust_angle_flag_) {
    return false;
  }

  double angle = current_point.angle;
  double delta = fabs(angle - target_angle_);
  RCLCPP_DEBUG(logger_,
               "Adjust angle...,current angle=%f, target angle=%f, delta=%f",
               angle, target_angle_, delta);
  if (delta < 0.05) {
    RCLCPP_INFO(logger_,
                "Adjust angle...,current angle=%f, target angle=%f, delta=%f",
                angle, target_angle_, delta);
    return true;
  }
  return false;
}

bool ReducedTwistServiceClient::exceed_target_angle(point_2d &current_point) {
  if (!adjust_angle_flag_) {
    return false;
  }

  double angle = current_point.angle;
  double delta = fabs(angle - target_angle_);
  if ((last_delta_ != 0) && (last_delta_ < delta) && (last_delta_ < 0.1)) {
    RCLCPP_INFO(
        logger_,
        "Exceed target angle,last delta angele(%f) < current delta ngle(%f)",
        last_delta_, delta);
    return true;
  }

  RCLCPP_DEBUG(logger_,
               "Adjust angle, last delta angele(%f) > current delte angle(%f)",
               last_delta_, delta);
  last_delta_ = delta;
  return false;
}

bool ReducedTwistServiceClient::arrive_target_linear_odom_scope(
    point_2d &current_point) {
  if (!adjust_linear_odom_flag_) {
    return false;
  }

  double distance_x = current_point.x - target_point_.x;
  double distance_y = current_point.y - target_point_.y;
  double delta = sqrt(distance_x * distance_x + distance_y * distance_y);
  RCLCPP_INFO(logger_,
              "Adjust linear odom..., current point(%f,%f), target "
              "point=(%f,%f), delta=%f",
              current_point.x, current_point.y, target_point_.x,
              target_point_.y, delta);
  if (delta < 0.05) {
    return true;
  }
  return false;
}

bool ReducedTwistServiceClient::finish_angle_adjustment(uint32_t timeout) {
  auto start_time = steady_clock_.now();

  while (true) {
    point_2d current_point;
    get_current_point2(current_point);

    if (arrive_target_angle_) {
      RCLCPP_INFO(logger_, "Arrive or exceed the angle adjustment");
      break;
    }

    if (arrive_target_angle_scope(current_point)) {
      RCLCPP_INFO(logger_, "finish_angle_adjustment: Arrive angle adjustment");
      break;
    }

    if (exceed_target_angle(current_point)) {
      RCLCPP_INFO(logger_, "finish_angle_adjustment:Exceed angle adjustment");
      break;
    }
    auto duration_time = steady_clock_.now() - start_time;
    uint32_t duration = duration_time.seconds() * 1000; // ms
    if (duration > timeout) {
      RCLCPP_INFO(logger_,
                  "angle adjustment time, real duration=%d ms, timeout=%d ms",
                  duration, timeout);
      return true;
    }
    usleep(200 * 1000); // sleep 200ms
  }

  return false;
}

void ReducedTwistServiceClient::get_current_point2(point_2d &current_point) {
  if (get_current_point_cb_ != nullptr) {
    get_current_point_cb_(current_point);

    acquire_point_lock();
    current_point_.x = current_point.x;
    current_point_.y = current_point.y;
    current_point_.angle = current_point.angle;
    release_point_lock();
  } else {
    RCLCPP_ERROR(logger_, "get_current_point_cb_ is nullptr");
  }
}
} // namespace navigation_manager
} // namespace qrb
