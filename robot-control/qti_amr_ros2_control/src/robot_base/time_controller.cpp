// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_ros2_control/robot_base/time_controller.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

#include "qti_amr_robot_base/time_manager.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
using TimeManager = robot_base::TimeManager;

TimeController::TimeController(rclcpp::Node::SharedPtr node) : node_(std::move(node))
{
  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
}

void TimeController::keep_time_sync()
{
  RCLCPP_INFO(node_->get_logger(), "TimeController: time test start");
  if (!TimeManager::get_instance().test_transport_latency()) {
    RCLCPP_ERROR(node_->get_logger(), "TimeController: test latency failed");
    return;
  }

  RCLCPP_INFO(node_->get_logger(), "TimeController: time test done");
  sync_time_if_need();
  time_sync_timer_ = node_->create_wall_timer(
      std::chrono::minutes(30), [this] { sync_time_if_need(); }, callback_group_);
}

void TimeController::sync_time_if_need()
{
  if (!TimeManager::get_instance().need_time_sync()) {
    return;
  }
  if (!TimeManager::get_instance().trigger_time_sync()) {
    RCLCPP_ERROR(node_->get_logger(), "TimeController: sync time failed");
  }
}

}  // namespace ros2_control
}  // namespace qti_amr_robot_control
