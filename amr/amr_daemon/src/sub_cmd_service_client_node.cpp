/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/sub_cmd_service_client_node.hpp"

constexpr char const * node_name = "sub_cmd_service_client";
constexpr char const * service_name = "sub_cmd";

namespace amr_daemon
{

SubCmdServiceClientNode::SubCmdServiceClientNode() : Node(node_name)
{
  init_client();
  RCLCPP_INFO(this->get_logger(), "Creating");
}

SubCmdServiceClientNode::~SubCmdServiceClientNode()
{
  RCLCPP_INFO(this->get_logger(), "Destroying");
}

bool SubCmdServiceClientNode::handle_sub_cmd(uint8_t sub_cmd)
{
  RCLCPP_INFO(this->get_logger(), "handle_sub_cmd: %s",
            StringUtil::subcmd_to_string(sub_cmd).c_str());
  // get request
  auto request = std::make_shared<SubCmd::Request>();
  request->subcommand = sub_cmd;

  if (!wait_for_service()) {
    return false;
  }

  // send request and return result
  return send_and_wait_for_request(request);
}

bool SubCmdServiceClientNode::wait_for_service()
{
  // wait for connectting service
  while (!client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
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

bool SubCmdServiceClientNode::send_and_wait_for_request(SubCmd::Request::SharedPtr request)
{
  using ServiceResponseFuture =
      rclcpp::Client<amr_interfaces::srv::SubCmd>::SharedFuture;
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
    RCLCPP_INFO(this->get_logger(), "api is excuted successful");
  } else {
    RCLCPP_ERROR(this->get_logger(), "api is excuted failed");
  }
  return response_result_;
}

void SubCmdServiceClientNode::init_client()
{
  RCLCPP_INFO(this->get_logger(), "init_client");
  client_ = this->create_client<SubCmd>(service_name);
}
}