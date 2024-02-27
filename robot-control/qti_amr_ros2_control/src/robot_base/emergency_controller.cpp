// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_ros2_control/robot_base/emergency_controller.hpp"

#include <bits/stdint-uintn.h>

#include <chrono>
#include <utility>

using namespace std::placeholders;

namespace qti_amr_robot_control
{
namespace ros2_control
{
using EmergencyManager = robot_base::EmergencyManager;
using EmergencyCmd = qti_amr_ros2_control_interfaces::srv::EmergencyCmd;
using EmergencyEvent = qti_amr_ros2_control_interfaces::msg::EmergencyEvent;

EmergencyController::EmergencyController(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

void EmergencyController::run()
{
  RCLCPP_INFO(node_->get_logger(), "EmergencyController: start running...");

  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;

  emergency_cmd_server_ = node_->create_service<EmergencyCmd>("emergency_cmd",
      std::bind(&EmergencyController::emergency_avoidance_cmd_callback, this, _1, _2, _3),
      rmw_qos_profile_services_default, callback_group_);

  emergency_event_pub_ = node_->create_publisher<EmergencyEvent>("emergency_event", 10);

  EmergencyManager::get_instance().register_emergency_event_callback(
      std::bind(&EmergencyController::publish_emergency_event, this, _1));
}

void EmergencyController::emergency_avoidance_cmd_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<EmergencyCmd::Request> request,
    std::shared_ptr<EmergencyCmd::Response> response)
{
  RCLCPP_INFO(node_->get_logger(), "EmergencyController: set emergency, mode: %d", request->mode);
  auto result = false;
  if (true == request->mode) {
    result = EmergencyManager::get_instance().emergency_avoidance_enable();
  } else {
    result = EmergencyManager::get_instance().emergency_avoidance_disable();
  }
  response->result = result;
  RCLCPP_INFO(node_->get_logger(), "EmergencyController: set emergency result: %d", result);
}

void EmergencyController::publish_emergency_event(const robot_base::EmergencyEvent& event)
{
  EmergencyEvent msg;
  msg.type = static_cast<uint8_t>(event.type);
  msg.trigger_sensor = event.trigger_sensor;
  emergency_event_pub_->publish(msg);
}

}  // namespace ros2_control
}  // namespace qti_amr_robot_control