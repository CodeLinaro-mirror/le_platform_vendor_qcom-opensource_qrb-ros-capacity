// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_ros2_control/robot_base/exception_controller.hpp"

#include <bits/stdint-uintn.h>

#include <chrono>
#include <utility>

#include "qti_amr_robot_base/charger_manager.hpp"
#include "qti_amr_robot_base/motion_manager.hpp"

using namespace std::placeholders;

namespace qti_amr_robot_control
{
namespace ros2_control
{
using qti_amr_ros2_control_interfaces::msg::Exception;
using robot_base::ChargerManager;
using robot_base::MotionManager;

ExceptionController::ExceptionController(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

void ExceptionController::run()
{
  RCLCPP_INFO(node_->get_logger(), "ExceptionController: start running...");

  exception_pub_ = node_->create_publisher<Exception>("exception", 30);

  MotionManager::get_instance().register_exception_callback(
      [this](const robot_base::MotionException& e) { publish_exception(e); });

  ChargerManager::get_instance().register_exception_callback(
      [this](const robot_base::ChargerException& e) { publish_exception(e); });
}

void ExceptionController::publish_exception(const robot_base::Exception& exception)
{
  Exception msg;
  msg.type = exception.type();
  msg.id = exception.id();
  msg.message = exception.message();
  exception_pub_->publish(msg);
}

}  // namespace ros2_control
}  // namespace qti_amr_robot_control