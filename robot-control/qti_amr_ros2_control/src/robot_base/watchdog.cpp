// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_ros2_control/robot_base/watchdog.hpp"

#include <chrono>
#include <utility>

#include "qti_amr_robot_base/watchdog.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
Watchdog::Watchdog(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

bool Watchdog::reset_robot_base()
{
  return robot_base::Watchdog::get_instance().reset_robot_base();
}

bool Watchdog::shutdown_robot_base()
{
  return robot_base::Watchdog::get_instance().shutdown_robot_base();
}

void Watchdog::start_watch()
{
  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  watchdog_timer_ = node_->create_wall_timer(
      std::chrono::seconds(10), [this] { watchdog_timer_callback(); }, callback_group_);
}

void Watchdog::watchdog_timer_callback()
{
  if (!robot_base::Watchdog::get_instance().alive()) {
    RCLCPP_ERROR(node_->get_logger(), "Watchdog: robot base not alive");
  }
}

}  // namespace ros2_control
}  // namespace qti_amr_robot_control