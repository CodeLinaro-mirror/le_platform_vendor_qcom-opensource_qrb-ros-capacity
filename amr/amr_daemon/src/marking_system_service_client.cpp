/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/marking_system_service_client.hpp"

constexpr char const * node_name = "marking_system_service_client";
constexpr char const * service_name = "marking_system";

namespace amr_daemon
{
MarkingSystemServiceClient::MarkingSystemServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

MarkingSystemServiceClient::~MarkingSystemServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

int8_t MarkingSystemServiceClient::add_marked_narrow_area(
      narrow_area& area)
{
  RCLCPP_INFO(logger_, "add_marked_narrow_area");
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::AddMarkedNarrowArea;
  request->narrow_area[0] = area.x1;
  request->narrow_area[1] = area.y1;
  request->narrow_area[2] = area.x2;
  request->narrow_area[3] = area.y2;
  request->narrow_area[4] = area.x3;
  request->narrow_area[5] = area.y3;
  request->narrow_area[6] = area.x4;
  request->narrow_area[7] = area.y4;

  return send_api_request(request);
}

int8_t MarkingSystemServiceClient::add_marked_point(point_2d& point)
{
  RCLCPP_INFO(logger_, "add_marked_point");
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::AddMarkedPoint;
  request->point.x = point.x;
  request->point.y = point.y;
  request->point.z = point.angle;

  return send_api_request(request);
}

bool MarkingSystemServiceClient::get_marked_narrow_area_list(vector<double>& narrow_area)
{
  RCLCPP_INFO(logger_, "get_marked_narrow_area_list");
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::GetMarkedNarrowAreaList;

  if(send_api_request(request, narrow_area) > 0) {
    return true;
  }
  return false;
}

bool MarkingSystemServiceClient::get_marked_point_list(uint32_t id, vector<point_2d>& points)
{
  RCLCPP_INFO(logger_, "get_marked_point_list: %d", id);
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::GetMarkedPointList;
  request->narrow_area_id = id;

  if(send_api_request(request, points) > 0) {
    return true;
  }
  return false;
}

bool MarkingSystemServiceClient::delete_marked_narrow_area(uint32_t id)
{
  RCLCPP_INFO(logger_, "delete_marked_narrow_area:%d", id);
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::DeleteMarkedNarrowArea;
  request->narrow_area_id = id;

  if(send_api_request(request) > 0) {
    return true;
  }
  return false;
}

bool MarkingSystemServiceClient::delete_marked_point(point_2d& point)
{
  RCLCPP_INFO(logger_, "delete_marked_point");
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::DeleteMarkedPoint;
  request->point.x = point.x;
  request->point.y = point.y;
  request->point.z = point.angle;

  if(send_api_request(request) > 0) {
    return true;
  }
  return false;
}

bool MarkingSystemServiceClient::check_anchor_point()
{
  RCLCPP_INFO(logger_, "check_anchor_point");
  auto request = std::make_shared<NarrowArea::Request>();
  request->api_id = (uint8_t)APIID::CheckAnchorPoint;

  if(send_api_request(request) > 0) {
    return true;
  }
  return false;
}

int8_t MarkingSystemServiceClient::send_api_request(
  NarrowArea::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  vector<double> narrow_area;
  vector<point_2d> points;

  return send_and_wait_for_request(request, narrow_area, points);
}

int8_t MarkingSystemServiceClient::send_api_request(
  NarrowArea::Request::SharedPtr request, vector<double>& narrow_area)
{
  if (!wait_for_service()) {
    return false;
  }

  vector<point_2d> points;

  return send_and_wait_for_request(request, narrow_area, points);
}

int8_t MarkingSystemServiceClient::send_api_request(
  NarrowArea::Request::SharedPtr request, vector<point_2d>& points)
{
  if (!wait_for_service()) {
    return false;
  }

  vector<double> narrow_area;

  return send_and_wait_for_request(request, narrow_area, points);
}

bool MarkingSystemServiceClient::wait_for_service()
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

int8_t MarkingSystemServiceClient::send_and_wait_for_request(
      NarrowArea::Request::SharedPtr request, vector<double>& narrow_area, vector<point_2d>& points)
{
  using ServiceResponseFuture =
      rclcpp::Client<NarrowArea>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();
    narrow_area_.clear();
    points_.clear();
    uint32_t len  = result->narrow_area.size();
    for(uint32_t i = 0; i < len; i++) {
      narrow_area_.push_back(result->narrow_area[i]);
    }
    point_2d p1,p2;
    p1.x = result->point1.x;
    p1.y = result->point1.y;
    p1.angle = result->point1.z;
    points_.push_back(p1);
    p2.x = result->point2.x;
    p2.y = result->point2.y;
    p2.angle = result->point2.z;
    points_.push_back(p2);
    RCLCPP_INFO(logger_, "----result=%d",result->result);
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
  narrow_area.assign(narrow_area_.begin(), narrow_area_.end());
  points.assign(points_.begin(), points_.end());
  return response_result_;
}

void MarkingSystemServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<NarrowArea>(service_name);
}
}