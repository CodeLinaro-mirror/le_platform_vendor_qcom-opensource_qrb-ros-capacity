/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/follow_path_service_server.hpp"
#include <float.h>

constexpr char const * node_name = "follow_path_service_server";
constexpr char const * service_name = "follow_path";

using namespace std::placeholders;
using namespace std;

namespace navigator
{
FollowPathServiceServer::FollowPathServiceServer(
               std::shared_ptr<FollowPathManager>& manager)
  : Node(node_name), follow_path_manager_(manager)
{
  RCLCPP_INFO(logger_, "Creating");
  init_server();
}

FollowPathServiceServer::~FollowPathServiceServer()
{
  RCLCPP_INFO(logger_, "Destroying");
}

void FollowPathServiceServer::init_server()
{
  service_ = this->create_service<FollowPathService>(
    service_name,
    std::bind(&FollowPathServiceServer::receive_request,
    this,
    _1,
    _2));
}

void FollowPathServiceServer::receive_request(
    const std::shared_ptr<FollowPathService::Request> request,
    std::shared_ptr<FollowPathService::Response> response)
{
  uint8_t api_id = request->api_id;
  RCLCPP_INFO(logger_, "api id: %s", StringUtil::api_id_to_string(api_id).c_str());

  switch ((APIID)api_id) {
    case APIID::GenerateFollowPath:
    { uint32_t len = request->path.size();
      RCLCPP_INFO(logger_, "len=%d",len);
      if (request->path.empty()) {
        RCLCPP_INFO(logger_, "path is empty");
        response->result = 0;
        break;
      }
      vector<point_2d> waypoints;
      for(auto& p : request->path) {
        point_2d point;
        point.x = p.x;
        point.y = p.y;
        point.angle = p.z;
        waypoints.push_back(point);
      }
      uint8_t id = follow_path_manager_->generate_follow_path(waypoints);
      RCLCPP_INFO(logger_, "generate follow path(%d)", id);
      response->result = id;
      break;
    }
    case APIID::RemoveFollowPath:
    {
      uint8_t id = request->follow_path_id;
      bool res = follow_path_manager_->remove_follow_path(id);
      RCLCPP_INFO(logger_, "remove follow path, res = %d", res);
      response->result = res ? 1 : 0;
      break;
    }
    default:
      RCLCPP_ERROR(logger_, "api id is error");
      break;
  }
}
}