/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/position_mode_service_client.hpp"

constexpr char const * node_name = "position_mode_service_client";
constexpr char const * service_name = "position_mode";

namespace amr_daemon
{
PositionModeServiceClient::PositionModeServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

PositionModeServiceClient::~PositionModeServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool PositionModeServiceClient::change_mode(uint8_t mode)
{
  RCLCPP_INFO(logger_, "change_mode");
  auto request = std::make_shared<PositionMode::Request>();
  request->api_id = (uint8_t)APIID::ChangeMode;
  request->mode = mode;

  return send_api_request(request);
}

bool PositionModeServiceClient::adjust_angle(double angle)
{
  RCLCPP_INFO(logger_, "adjust_angle");
  auto request = std::make_shared<PositionMode::Request>();
  request->api_id = (uint8_t)APIID::AdjustAngle;
  request->angle = angle;

  return send_api_request(request);
}

bool PositionModeServiceClient::adjust_linear_odom(double odom)
{
  RCLCPP_INFO(logger_, "adjust_linear_odom");
  auto request = std::make_shared<PositionMode::Request>();
  request->api_id = (uint8_t)APIID::AdjustLinearOdom;
  request->linear_odom = odom;

  return send_api_request(request);
}

int8_t PositionModeServiceClient::send_api_request(
  PositionMode::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  if(send_and_wait_for_request(request) == 0) {
    return false;
  }
  return true;
}

bool PositionModeServiceClient::wait_for_service()
{
  // wait for connectting service
  while (!client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

int8_t PositionModeServiceClient::send_and_wait_for_request(
  PositionMode::Request::SharedPtr request)
{
  using ServiceResponseFuture =
      rclcpp::Client<PositionMode>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d",result->result);
    response_result_ = result->result;
    cv_.notify_one();
  };
  auto future_result = client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (response_result_ > 0) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return response_result_;
}

void PositionModeServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<PositionMode>(service_name);
}
}