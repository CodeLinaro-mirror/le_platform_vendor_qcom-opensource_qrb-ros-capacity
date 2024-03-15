/*
 * ​​​​​Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/reduced_twist_service_client.hpp"

#include <chrono>
#include <functional>
#include <iostream>
#include <memory>

using namespace std::chrono_literals;

namespace navigator
{
ReducedTwistServiceClient::ReducedTwistServiceClient(const rclcpp::NodeOptions& options)
  : Node("reduce_twist_client", options)
{
  client_ = this->create_client<navigator_interfaces::srv::ReducedTwist>("reduce_twist");
  pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  execute_resulte_ = false;
  adjust_angle_flag_ = false;
  adjust_linear_odom_flag_ = false;
}

ReducedTwistServiceClient::~ReducedTwistServiceClient()
{
}

void ReducedTwistServiceClient::send_request(
  navigator_interfaces::srv::ReducedTwist::Request::SharedPtr request)
{
  uint16_t wait_count = 0;
  while (!client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return;
    }
    wait_count++;
    RCLCPP_INFO(logger_, "service not available, waiting again(%d)...", wait_count);
    if (wait_count > 3) {
      RCLCPP_ERROR(logger_, "Send request failed due to wait timeout.");
      return;
    }
  }
  using ServiceResponseFuture =
      rclcpp::Client<navigator_interfaces::srv::ReducedTwist>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();
    execute_resulte_ = result->result;
    RCLCPP_INFO(logger_, "response_received_callback");
    //TODO:
    //cv_.notify_one();
  };
  auto future_result = client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  std::cv_status timeout = cv_.wait_for(lck, std::chrono::seconds(SERVICE_RESPONSE_TIMEOUT));
  if (timeout == std::cv_status::timeout) {
    RCLCPP_WARN(logger_, "Service response timeout");
    //TODO:
    //execute_resulte_ = false;
  }
}

void ReducedTwistServiceClient::update_current_point(point_2d& current_point)
{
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
    execute_resulte_ = true;
    cv_.notify_one();
  }

  if (exceed_target_angle(current_point)) {
    RCLCPP_INFO(logger_, "Exceed angle adjustment");
    execute_resulte_ = true;
    cv_.notify_one();
  }

  if (arrive_target_linear_odom_scope(current_point)) {
    RCLCPP_INFO(logger_, "Arrive linear odom adjustment");
    execute_resulte_ = true;
    cv_.notify_one();
  }
}

void ReducedTwistServiceClient::get_current_point(point_2d& current_point)
{
  acquire_point_lock();
  current_point.x = current_point_.x;
  current_point.y = current_point_.y;
  current_point.angle = current_point_.angle;
  release_point_lock();
}

void ReducedTwistServiceClient::acquire_point_lock()
{
  point_mtx_.lock();
}

void ReducedTwistServiceClient::release_point_lock()
{
  point_mtx_.unlock();
}

bool ReducedTwistServiceClient::adjust_angle(double adjusted_angle, double target_angle)
{
  if (ENABLE_POSITION_MODE) {
    return adjust_angle_for_position_mode(adjusted_angle);
  } else {
    return adjust_angle_for_speed_mode(adjusted_angle, target_angle);
  }
}

bool ReducedTwistServiceClient::adjust_angle(double adjusted_angle)
{
  if (ENABLE_POSITION_MODE) {
    return adjust_angle_for_position_mode(adjusted_angle);
  }
  return false;
}

bool ReducedTwistServiceClient::adjust_angle_for_position_mode(double adjusted_angle)
{
  RCLCPP_INFO(logger_, "adjust angle %f on position mode", adjusted_angle);
  auto request = std::make_shared<navigator_interfaces::srv::ReducedTwist::Request>();
  request->header.stamp = get_clock()->now();
  request->request_type = 1;
  request->rotation_angle = adjusted_angle;
  send_request(request);
  return execute_resulte_;
}

bool ReducedTwistServiceClient::adjust_angle_for_speed_mode(
  double adjusted_angle, double target_angle)
{
  RCLCPP_INFO(logger_, "adjust angle %f on speed mode", adjusted_angle);
  last_delta_ = 0;
  point_2d start_point;
  get_current_point(start_point);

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
    RCLCPP_WARN(logger_, "Ignore angle adjustment due to adjusted_angle is zero");
    return false;
  }

  send_velocity(twist);
  adjust_angle_flag_ = true;
  target_angle_ = target_angle;

  auto start_time = steady_clock_.now();
  //real velocity is smaller, so add the adjustment duration
  uint32_t adjustment_duration = uint32_t(fabs(adjusted_angle / ANGULAR_VELOCITY) * 1000) * 5;

  std::unique_lock<std::mutex> lck(mtx_);
  std::cv_status timeout = cv_.wait_for(lck, std::chrono::milliseconds(adjustment_duration));
  if (timeout == std::cv_status::timeout) {
    point_2d end_point;
    get_current_point(end_point);
    double real_adjust_angle = end_point.angle - start_point.angle;
    RCLCPP_ERROR(logger_,
      "Complete angle adjustment after %d ms, set adjustment angle=%f, real adjustment angle=%f",
     adjustment_duration, adjusted_angle, real_adjust_angle);
  } else {
    auto duration = steady_clock_.now() - start_time;
    point_2d end_point;
    get_current_point(end_point);
    double real_adjust_angle = end_point.angle - start_point.angle;
    RCLCPP_INFO(logger_, "Complete angle adjustment after arriving scope, "
      "duration=%f s,adjustment duration=%f s,set adjustment angle=%f,real adjustment angle=%f",
      duration.seconds(), fabs(adjusted_angle / 0.1), adjusted_angle, real_adjust_angle);
  }

  execute_resulte_ = true;
  adjust_angle_flag_ = false;
  target_angle_ = 0;

  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_velocity(twist);

  return execute_resulte_;
}

bool ReducedTwistServiceClient::change_mode(int mode)  // 1: position, 2: velocity
{
  if (ENABLE_POSITION_MODE) {
    return change_mode_for_position_mode(mode);
  } else {
    return change_mode_for_speed_mode(mode);
  }
}

bool ReducedTwistServiceClient::change_mode_for_position_mode(int mode)
{
  RCLCPP_INFO(logger_, "change mode: %d", mode);
  auto request = std::make_shared<navigator_interfaces::srv::ReducedTwist::Request>();
  request->header.stamp = get_clock()->now();
  request->request_type = 0;
  request->change_mode = mode;
  send_request(request);
  return execute_resulte_;
}

bool ReducedTwistServiceClient::change_mode_for_speed_mode(int mode)
{
  RCLCPP_INFO(logger_, "change mode: %d", mode);
  position_mode_ = mode;
  return true;
}

bool ReducedTwistServiceClient::adjust_linear_odom(double adjusted_linear_odom)
{
  if (ENABLE_POSITION_MODE) {
    return adjust_linear_odom_for_position_mode(adjusted_linear_odom);
  }
  return false;
}

bool ReducedTwistServiceClient::adjust_linear_odom(
  double adjusted_linear_odom, point_2d& target_point)
{
  if (ENABLE_POSITION_MODE) {
    return adjust_linear_odom_for_position_mode(adjusted_linear_odom);
  } else {
    return adjust_linear_odom_for_speed_mode(adjusted_linear_odom, target_point);
  }
}

bool ReducedTwistServiceClient::adjust_linear_odom_for_position_mode(double adjusted_linear_odom)
{
  RCLCPP_INFO(logger_, "adjust linear odom: %f", adjusted_linear_odom);
  auto request = std::make_shared<navigator_interfaces::srv::ReducedTwist::Request>();
  request->header.stamp = get_clock()->now();
  request->request_type = 2;
  request->forward_mileage = adjusted_linear_odom;
  send_request(request);
  return execute_resulte_;
}

bool ReducedTwistServiceClient::adjust_linear_odom_for_speed_mode(
  double adjusted_linear_odom, point_2d& target_point)
{
  RCLCPP_INFO(logger_, "adjust linear odom: %f to target point(%.2f,%.2f,%.2f)",
   adjusted_linear_odom, target_point.x, target_point.y, target_point.angle);

  geometry_msgs::msg::Twist twist;
  if (adjusted_linear_odom > 0) {
    twist.linear.x = LINEAR_VELOCITY;
  } else if (adjusted_linear_odom < 0) {
    twist.linear.x = -LINEAR_VELOCITY;
  } else {
    RCLCPP_WARN(logger_, "Ignore linear odom adjustment due to adjusted_angle is zero");
    return false;
  }
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_velocity(twist);
  adjust_linear_odom_flag_ = true;
  target_point_ = target_point;

  auto start_time = steady_clock_.now();
  uint32_t adjustment_duration = uint32_t(fabs(adjusted_linear_odom / 0.1) * 1000);

  std::unique_lock<std::mutex> lck(mtx_);
  std::cv_status timeout = cv_.wait_for(lck, std::chrono::milliseconds(adjustment_duration));
  if (timeout == std::cv_status::timeout) {
    RCLCPP_ERROR(logger_, "Complete linear odom adjustment after %d ms", adjustment_duration);
  } else {
    auto duration = steady_clock_.now() - start_time;
    RCLCPP_INFO(logger_,
      "===Complete linear odom adjustment after arriving scope,duration=%f,adjustment duration=%f",
      duration, fabs(adjusted_linear_odom / 0.1));
  }

  execute_resulte_ = true;
  adjust_linear_odom_flag_ = false;

  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
  send_velocity(twist);

  return execute_resulte_;
}

void ReducedTwistServiceClient::send_velocity(geometry_msgs::msg::Twist& velocity)
{
  RCLCPP_INFO(logger_, "send velocity(%.2f, %.2f, %.2f) to robot", velocity.linear.x,
               velocity.linear.y, velocity.angular.z);
  pub_->publish(velocity);
}

bool ReducedTwistServiceClient::arrive_target_angle_scope(point_2d& current_point)
{
  if (!adjust_angle_flag_) {
    return false;
  }

  double angle = current_point.angle;
  double delta = fabs(angle - target_angle_);
  RCLCPP_DEBUG(logger_, "Adjust angle...,current angle=%f, target angle=%f, delta=%f",
              angle, target_angle_, delta);
  if (delta < 0.05) {
    return true;
  }
  return false;
}

bool ReducedTwistServiceClient::exceed_target_angle(point_2d& current_point)
{
  if (!adjust_angle_flag_) {
    return false;
  }

  double angle = current_point.angle;
  double delta = fabs(angle - target_angle_);
  if ((last_delta_ != 0) && (last_delta_ < delta) && (last_delta_ < 0.1)) {
    RCLCPP_INFO(logger_, "---Exceed target angle,last delta angele(%f) < current delta ngle(%f)---",
              last_delta_, delta);
    return true;
  }

  RCLCPP_INFO(logger_, "Adjust angle, last delta angele(%f) > current delta ngle(%f)",
              last_delta_, delta);
  last_delta_ = delta;
  return false;
}

bool ReducedTwistServiceClient::arrive_target_linear_odom_scope(point_2d& current_point)
{
  if (!adjust_linear_odom_flag_) {
    return false;
  }

  double distance_x = current_point.x - target_point_.x;
  double distance_y = current_point.y - target_point_.y;
  double delta = sqrt(distance_x * distance_x + distance_y * distance_y);
  RCLCPP_INFO(logger_,
    "Adjust linear odom..., current point(%f,%f), target point=(%f,%f), delta=%f",
    current_point.x, current_point.y, target_point_.x, target_point_.y, delta);
  if (delta < 0.05) {
    return true;
  }
  return false;
}
}//namespace navigator
