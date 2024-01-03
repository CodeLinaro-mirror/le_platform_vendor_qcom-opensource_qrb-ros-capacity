/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/exception_subscriber.hpp"

constexpr char const* node_name = "navigation_exception_sub";
constexpr char const* topic_name = "exception";

namespace navigator
{
using namespace std::placeholders;

ExceptionSubscriber::ExceptionSubscriber(std::shared_ptr<GlobalPathPlanner> & global_path_planner,
                                         std::shared_ptr<FollowPathPlanner> & follow_path_planner)
  : Node(node_name),
  global_path_planner_(global_path_planner),
  follow_path_planner_(follow_path_planner)
{
  RCLCPP_INFO(this->get_logger(), "Creating");
  init_subscriber();
  emergency_braking_ = false;
}

ExceptionSubscriber::~ExceptionSubscriber()
{
  RCLCPP_INFO(this->get_logger(), "Destroying");
}

void ExceptionSubscriber::init_subscriber()
{
  subscriber_ = this->create_subscription<Exception>(
    topic_name, 10, std::bind(&ExceptionSubscriber::topic_callback, this, _1));

  laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), std::bind(&ExceptionSubscriber::laser_callback, this, _1));
}

void ExceptionSubscriber::topic_callback(const Exception::SharedPtr msg)
{
  bool exception = msg->amr_exception;
  if (exception) {
    RCLCPP_INFO(this->get_logger(), "amr_exception, error_code: %d", msg->error_code);
  } else {
    RCLCPP_INFO(this->get_logger(), "normal");
  }

  if (global_path_planner_ !=  nullptr) {
    global_path_planner_->handle_amr_exception(exception);
  }

  if (follow_path_planner_ !=  nullptr) {
    follow_path_planner_->handle_amr_exception(exception);
  }
}

void ExceptionSubscriber::laser_callback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  uint32_t len = scan->ranges.size();
  for (uint32_t i = 0; i < len; i++) {
    double range = scan->ranges[i];
    if ((range < 0.15) && (range >= scan->range_min)) {
      RCLCPP_INFO(this->get_logger(),
	     "=====================Prevent collision, range:%f======================", range);
      if (global_path_planner_ !=  nullptr) {
        global_path_planner_->handle_amr_exception(true);
        emergency_braking_ = true;
        return;
      }
    }
  }
  if (emergency_braking_) {
    if (global_path_planner_ !=  nullptr) {
        global_path_planner_->handle_amr_exception(false);
        emergency_braking_ = false;
      }
  }
}

}  // namespace navigator