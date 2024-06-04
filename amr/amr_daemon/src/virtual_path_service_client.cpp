/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/virtual_path_service_client.hpp"

constexpr char const * node_name = "virtual_path_service_client";
constexpr char const * service_name = "virtual_path";

namespace amr_daemon
{
VirtualPathServiceClient::VirtualPathServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

VirtualPathServiceClient::~VirtualPathServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

uint32_t VirtualPathServiceClient::add_waypoint(point_2d& point)
{
  RCLCPP_INFO(logger_, "add_waypoint");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::AddWaypoint;
  request->waypoint.x = point.x;
  request->waypoint.y = point.y;
  request->waypoint.z = point.angle;

  if(send_api_request(request) == 0) {
    return 0;
  }
  return response_waypoint_id_;
}

bool VirtualPathServiceClient::remove_waypoint(uint32_t id)
{
  RCLCPP_INFO(logger_, "remove_waypoint");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::RemoveWaypoint;
  request->waypoint_id = id;

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

bool VirtualPathServiceClient::get_waypoint_id_list(vector<uint32_t>& buf)
{
  RCLCPP_INFO(logger_, "get_waypoint_id_list");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::GetWaypointIDList;
  response_waypoint_id_list_.clear();

  if(send_api_request(request) == 0) {
    return false;
  }

  buf.assign(response_waypoint_id_list_.begin(), response_waypoint_id_list_.end());
  return true;
}

bool VirtualPathServiceClient::get_waypoint(uint32_t id, point_2d& point)
{
  RCLCPP_INFO(logger_, "get_waypoint");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::GetWaypoint;
  request->waypoint_id = id;

  if(send_api_request(request) == 0) {
    return false;
  }

  point.x = response_waypoint_.x;
  point.y = response_waypoint_.y;
  point.angle = response_waypoint_.angle;
  return true;
}

bool VirtualPathServiceClient::add_virtual_path(uint32_t id, vector<uint32_t>& waypoints)
{
  RCLCPP_INFO(logger_, "add_virtual_path");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::AddVirtualPath;
  request->waypoint_id = id;
  uint32_t len = waypoints.size();
  request->adjacent_waypoints.reserve(len);
  request->adjacent_waypoints.resize(len);
  RCLCPP_INFO(logger_, "len=%d",len);
  for(uint32_t i = 0; i < len; i++) {
    request->adjacent_waypoints[i] = waypoints[i];
  }

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

bool VirtualPathServiceClient::remove_virtual_path(uint32_t id, vector<uint32_t>& waypoints)
{
  RCLCPP_INFO(logger_, "remove_virtual_path");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::RemoveVirtualPath;
  request->waypoint_id = id;
  uint32_t len = waypoints.size();
  request->adjacent_waypoints.reserve(len);
  request->adjacent_waypoints.resize(len);
  for(uint32_t i = 0; i < len; i++) {
    request->adjacent_waypoints[i] = waypoints[i];
  }

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

bool VirtualPathServiceClient::get_virtual_path(uint32_t id, vector<uint32_t>& waypoints)
{
  RCLCPP_INFO(logger_, "get_virtual_path");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::GetVirtualPath;
  request->waypoint_id = id;
  response_adjacent_waypoints_.clear();

  if(send_api_request(request) == 0) {
    return false;
  }

  waypoints.assign(response_adjacent_waypoints_.begin(), response_adjacent_waypoints_.end());
  return true;
}

uint32_t VirtualPathServiceClient::add_target_waypoint(point_2d& point)
{
  RCLCPP_INFO(logger_, "add_target_waypoint");
  auto request = std::make_shared<VirtualPath::Request>();
  request->api_id = (uint8_t)APIID::AddTargetWaypoint;
  request->waypoint.x = point.x;
  request->waypoint.y = point.y;
  request->waypoint.z = point.angle;

  if(send_api_request(request) == 0) {
    return 0;
  }
  return response_waypoint_id_;
}

int8_t VirtualPathServiceClient::send_api_request(VirtualPath::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  return send_and_wait_for_response(request);
}

bool VirtualPathServiceClient::wait_for_service()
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

int8_t VirtualPathServiceClient::send_and_wait_for_response(
  VirtualPath::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<VirtualPath>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d", result->result);
    response_result_ = result->result;
    response_waypoint_id_ = result->waypoint_id;
    response_waypoint_.x = result->waypoint.x;
    response_waypoint_.y = result->waypoint.y;
    response_waypoint_.angle = result->waypoint.z;
    if(result->waypoint_id_list.size() != 0) {
      response_waypoint_id_list_.assign(
        result->waypoint_id_list.begin(), result->waypoint_id_list.end());
    }
    if(result->adjacent_waypoints.size() != 0) {
      response_adjacent_waypoints_.assign(
        result->adjacent_waypoints.begin(), result->adjacent_waypoints.end());
    }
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

void VirtualPathServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<VirtualPath>(service_name);
}
}