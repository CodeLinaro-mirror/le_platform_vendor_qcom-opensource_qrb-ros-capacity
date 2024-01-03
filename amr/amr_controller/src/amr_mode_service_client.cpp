/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_mode_service_client.h"

#include <chrono>
#include <functional>
#include <iostream>
#include <memory>

using namespace std::chrono_literals;

namespace amr_controller
{
AMRModeServiceClient::AMRModeServiceClient(const rclcpp::NodeOptions& options)
  : Node("amr_mode", options)
{
  client_ = this->create_client<amr_interfaces::srv::AMRMode>("amr_mode");
  execute_resulte_ = false;
}

AMRModeServiceClient::~AMRModeServiceClient()
{
}

void AMRModeServiceClient::send_request(
    const amr_interfaces::srv::AMRMode::Request::SharedPtr request)
{
  while (!client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
  }
  using ServiceResponseFuture =
      rclcpp::Client<amr_interfaces::srv::AMRMode>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();
    execute_resulte_ = result->result;
    cv_.notify_one();
  };
  auto future_result = client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);
}

bool AMRModeServiceClient::change_mode(AMRControlMode cm)
{
  uint8_t mode = (uint8_t)cm;
  RCLCPP_INFO(this->get_logger(), "change mode: %d", mode);
  auto request = std::make_shared<amr_interfaces::srv::AMRMode::Request>();
  request->header.stamp = get_clock()->now();
  request->change_mode = mode;
  send_request(request);
  return execute_resulte_;
}

bool AMRModeServiceClient::reset_odometer()
{
  RCLCPP_INFO(this->get_logger(), "reset odom");
  auto request = std::make_shared<amr_interfaces::srv::AMRMode::Request>();
  request->header.stamp = get_clock()->now();
  request->odometer = 0;
  send_request(request);
  return execute_resulte_;
}
}//namespace amr_controller
