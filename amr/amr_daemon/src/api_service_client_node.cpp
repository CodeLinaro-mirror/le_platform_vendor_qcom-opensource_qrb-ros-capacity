/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/api_service_client_node.hpp"

constexpr char const * node_name = "api_service_client";
constexpr char const * service_name = "api";

namespace amr_daemon
{

ApiServiceClientNode::ApiServiceClientNode() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

ApiServiceClientNode::~ApiServiceClientNode()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool ApiServiceClientNode::init_amr()
{
  RCLCPP_INFO(logger_, "init_amr");
  auto request = std::make_shared<API::Request>();
  request->api_id = (uint8_t)amr_daemon::APIID::InitAMR;

  return send_api_request(request);
}


bool ApiServiceClientNode::release_amr()
{
  RCLCPP_INFO(logger_, "release_amr");
  auto request = std::make_shared<API::Request>();
  request->api_id = (uint8_t)amr_daemon::APIID::ReleaseAMR;

  return send_api_request(request);
}

bool ApiServiceClientNode::set_developer_mode(bool enable_flag)
{
  RCLCPP_INFO(logger_, "set_developer_mode: %d", enable_flag);
  auto request = std::make_shared<API::Request>();
  request->api_id = (uint8_t)amr_daemon::APIID::EnableDeveloperMode;
  request->developer_mode = enable_flag;

  return send_api_request(request);
}

bool ApiServiceClientNode::me_completed()
{
  RCLCPP_INFO(logger_, "me_completed");
  auto request = std::make_shared<API::Request>();
  request->api_id = (uint8_t)amr_daemon::APIID::ME_Completed;

  return send_api_request(request);
}

bool ApiServiceClientNode::send_api_request(API::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  return send_and_wait_for_request(request);
}

bool ApiServiceClientNode::wait_for_service()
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

bool ApiServiceClientNode::send_and_wait_for_request(API::Request::SharedPtr request)
{
  using ServiceResponseFuture =
      rclcpp::Client<amr_interfaces::srv::API>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();
    response_result_ = result->result;
    cv_.notify_one();
  };
  auto future_result = client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (response_result_) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }
  return response_result_;
}

void ApiServiceClientNode::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<API>(service_name);
}
}