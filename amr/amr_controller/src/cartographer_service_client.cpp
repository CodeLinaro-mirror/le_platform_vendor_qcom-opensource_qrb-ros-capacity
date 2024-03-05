/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "cartographer_service_client.h"

constexpr char const * node_name = "cartographer_service_client";
constexpr char const * service_name = "qti_save_map";

namespace amr_controller
{
CartographerServiceClient::CartographerServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

CartographerServiceClient::~CartographerServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool CartographerServiceClient::destroy_cartographer_and_save_map()
{
  RCLCPP_INFO(logger_, "destroy_cartographer_and_save_map");
  auto request = std::make_shared<ME::Request>();
  request->filename = "map.pbstream";

  return send_me_request(request);
}


bool CartographerServiceClient::launch_cartographer_and_clear_map()
{
  RCLCPP_INFO(logger_, "launch_cartographer_and_clear_map");
  auto request = std::make_shared<ME::Request>();

  return send_me_request(request);
}

bool CartographerServiceClient::send_me_request(ME::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  return send_and_wait_for_request(request);
}

bool CartographerServiceClient::wait_for_service()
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

bool CartographerServiceClient::send_and_wait_for_request(ME::Request::SharedPtr request)
{
  using ServiceResponseFuture =
      rclcpp::Client<amr_interfaces::srv::ME>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();
    response_result_ = result->status;
    cv_.notify_one();
  };
  auto future_result = client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (response_result_.code == cartographer_ros_msgs::msg::StatusCode::OK) {
    RCLCPP_INFO(logger_, "cartographer excuted request successful");
    return true;
  } else {
    RCLCPP_ERROR(logger_, "cartographer excuted request failed");
    return false;
  }
}

void CartographerServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<ME>(service_name);
}

}