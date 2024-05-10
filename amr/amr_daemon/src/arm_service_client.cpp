/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/arm_service_client.hpp"

constexpr char const * node_name = "arm_service_client";
constexpr char const * service_name = "station_id";

namespace amr_daemon
{
ArmServiceClient::ArmServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

ArmServiceClient::~ArmServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool ArmServiceClient::record_compensated_position(uint32_t id)
{
  RCLCPP_INFO(logger_, "record_compensated_position");
  auto request = std::make_shared<ArmCmd::Request>();
  request->station_id = id;
  request->command_type = (uint8_t)CmdType::Record;

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

bool ArmServiceClient::compensate_position(uint32_t id)
{
  RCLCPP_INFO(logger_, "compensate_position");
  auto request = std::make_shared<ArmCmd::Request>();
  request->station_id = id;
  request->command_type = (uint8_t)CmdType::Compensate;

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

int8_t ArmServiceClient::send_api_request(ArmCmd::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  return send_and_wait_for_response(request);
}

bool ArmServiceClient::wait_for_service()
{
  // wait for connectting service
  while (!client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");
  }
  return true;
}

int8_t ArmServiceClient::send_and_wait_for_response(
  ArmCmd::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmCmd>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d", result->result);
    response_result_ = result->result;

    cv_.notify_one();
  };
  RCLCPP_INFO(logger_, "3");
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

void ArmServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<ArmCmd>(service_name);
}
}