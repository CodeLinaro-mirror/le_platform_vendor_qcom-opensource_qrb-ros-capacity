/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/marking_system_service_server.hpp"
#include <float.h>

constexpr char const * node_name = "marking_system_service_server";
constexpr char const * service_name = "marking_system";

using namespace std::placeholders;
namespace navigator
{
MarkingSystemServiceServer::MarkingSystemServiceServer(
               std::shared_ptr<TFSubscriber> & subscriber,
               std::shared_ptr<MannualMarker> & marker)
  : Node(node_name), tf_subscriber_(subscriber), mannual_marker_(marker)
{
  RCLCPP_INFO(logger_, "Creating");
  init_server();
}

MarkingSystemServiceServer::~MarkingSystemServiceServer()
{
  RCLCPP_INFO(logger_, "Destroying");
}

void MarkingSystemServiceServer::init_server()
{
  service_ = this->create_service<NarrowArea>(
    service_name,
    std::bind(&MarkingSystemServiceServer::receive_request,
    this,
    _1,
    _2));
}

void MarkingSystemServiceServer::receive_request(
    const std::shared_ptr<NarrowArea::Request> request,
    std::shared_ptr<NarrowArea::Response> response)
{
  uint8_t area_id = 0;
  narrow_area area;
  point_2d point;

  uint8_t api_id = parse_request_to_api(request);
  RCLCPP_INFO(logger_, "api id: %s", StringUtil::api_id_to_string(api_id).c_str());

  if (mannual_marker_ == nullptr) {
    RCLCPP_ERROR(logger_, "mannual_marker is nullptr");
    return;
  }

  switch ((APIID)api_id) {
    case APIID::AddMarkedNarrowArea:
    {
      parse_request_to_narrow_area(request, area);
      if (is_area_valid(area)) {
        area_id = mannual_marker_->add_marked_narrow_area(area);
        RCLCPP_INFO(logger_, "Add narrow area(id: %d)", area_id);
      }
      response->result = (int8_t)area_id;
      break;
    }
    case APIID::AddMarkedPoint:
    {
      uint8_t area_id;
      parse_request_to_2d_point(request, point);
      if (!is_point_valid(point)) {
        get_amr_current_position(point);
        RCLCPP_INFO(logger_, "Get the amr current position(%f,%f,%f)",
            point.x, point.y, point.angle);
      }
      if (is_point_valid(point)) {
        area_id = mannual_marker_->add_marked_point(point);
        RCLCPP_INFO(logger_, "Add point to anrrow area(id: %d)(%f,%f,%f) %s",
         area_id, point.x, point.y, point.angle, (area_id > 0) ? "seccussfully" : "failed");
      }
      response->result = (int8_t)area_id;
      break;
    }
    case APIID::GetMarkedNarrowAreaList:
    {
      map<uint8_t, narrow_info> infos = mannual_marker_->get_marked_narrow_info_list();
      uint32_t len = infos.size();
      if (len == 0) {
        response->result = (int8_t)BoolValue::FALSE;
        RCLCPP_INFO(logger_, "Get marked narrow area list failed due to no narrow area");
        break;
      }
      //a narrow area size is 9
      uint32_t narrow_area_len = len * 9;
      response->narrow_area.resize(narrow_area_len);
      uint32_t i = 0;
      for (auto& it : infos) {
        if (i >= narrow_area_len) {
          RCLCPP_ERROR(logger_, "Ignore...(%d >= %d)", i, narrow_area_len);
          break;
        }
        uint8_t id = it.first;
        response->narrow_area[0 + i] = (double)id;
        narrow_area area = it.second.area;
        response->narrow_area[1 + i] = area.point1_x;
        response->narrow_area[2 + i] = area.point1_y;
        response->narrow_area[3 + i] = area.point2_x;
        response->narrow_area[4 + i] = area.point2_y;
        response->narrow_area[5 + i] = area.point3_x;
        response->narrow_area[6 + i] = area.point3_y;
        response->narrow_area[7 + i] = area.point4_x;
        response->narrow_area[8 + i] = area.point4_y;
        i += 9;
        RCLCPP_INFO(logger_, "Get marked narrow area(%d)(%f,%f,%f,%f,%f,%f,%f,%f)",
          id,
          area.point1_x, area.point1_y,
          area.point2_x, area.point2_y,
          area.point3_x, area.point3_y,
          area.point4_x, area.point4_y);
      }
      response->result = (int8_t)BoolValue::TRUE;
      break;
    }
    case APIID::GetMarkedPointList:
    {
      area_id = parse_request_to_area_id(request);
      vector<point_2d> points = mannual_marker_->get_marked_point_list(area_id);
      uint32_t len = points.size();
      if (len == 1) {
        response->point1.x = points[0].x;
        response->point1.y = points[0].y;
        response->point1.z = points[0].angle;
        RCLCPP_INFO(logger_, "Get one marked point(%f,%f,%f) in narrow area(%d)",
            response->point1.x, response->point1.y, response->point1.z, area_id);
        response->result = (int8_t)BoolValue::TRUE;
      } else if (len == 2) {
        response->point1.x = points[0].x;
        response->point1.y = points[0].y;
        response->point1.z = points[0].angle;
        response->point2.x = points[1].x;
        response->point2.y = points[1].y;
        response->point2.z = points[1].angle;
        RCLCPP_INFO(logger_, "Get two marked point(%f,%f,%f)&(%f,%f,%f) in narrow area(%d)",
            response->point1.x, response->point1.y, response->point1.z,
            response->point2.x, response->point2.y, response->point2.z, area_id);
        response->result = (int8_t)BoolValue::TRUE;
      } else {
        RCLCPP_WARN(logger_, "Get point of area id(%d) failed because of no marked point",
                   area_id);
        response->result = (int8_t)BoolValue::FALSE;
      }
      break;
    }
    case APIID::DeleteMarkedNarrowArea:
    {
      area_id = parse_request_to_area_id(request);
      bool res = mannual_marker_->delete_marked_narrow_area(area_id);
      response->result = res ? (int8_t)BoolValue::TRUE : (int8_t)BoolValue::FALSE;
      RCLCPP_INFO(logger_, "Delete marked narrow area(id: %d), res=%d",
                 area_id, response->result);
      break;
    }
    case APIID::DeleteMarkedPoint:
    {
      parse_request_to_2d_point(request, point);
      if (is_point_valid(point)) {
        bool res = mannual_marker_->delete_marked_point(point);
        response->result = res ? (int8_t)BoolValue::TRUE : (int8_t)BoolValue::FALSE;
        RCLCPP_INFO(logger_, "Delete marked point, res=%d", response->result);
      } else {
        RCLCPP_INFO(logger_, "Delete marked point failed because point(%f,%f,%f) is invalid",
                    point.x, point.y, point.angle);
      }
      break;
    }
    case APIID::CheckAnchorPoint:
    {
      bool res = mannual_marker_->check_anchor_point();
      response->result = res ? (int8_t)BoolValue::TRUE : (int8_t)BoolValue::FALSE;
      RCLCPP_INFO(logger_, "Check anchor point, res=%d", response->result);
      break;
    }
    default:
      RCLCPP_INFO(logger_, "api id is error");
      break;
  }
}

void MarkingSystemServiceServer::get_amr_current_position(point_2d& point)
{
  if (tf_subscriber_ != nullptr) {
    geometry_msgs::msg::PoseStamped pose= tf_subscriber_->get_current_pose();
    convert_pose_to_2d_point(pose, point);
  }
}

uint8_t MarkingSystemServiceServer::parse_request_to_api(
  const std::shared_ptr<NarrowArea::Request> request)
{
  uint8_t api_id = request->api_id;
  return api_id;
}

uint8_t MarkingSystemServiceServer::parse_request_to_area_id(
  const std::shared_ptr<NarrowArea::Request> request)
{
  uint8_t narrow_area_id = request->narrow_area_id;
  return narrow_area_id;
}

void MarkingSystemServiceServer::parse_request_to_narrow_area(
  const std::shared_ptr<NarrowArea::Request>& request,
  narrow_area& area)
{
  area.point1_x = request->narrow_area[0];
  area.point1_y = request->narrow_area[1];
  area.point2_x = request->narrow_area[2];
  area.point2_y = request->narrow_area[3];
  area.point3_x = request->narrow_area[4];
  area.point3_y = request->narrow_area[5];
  area.point4_x = request->narrow_area[6];
  area.point4_y = request->narrow_area[7];
}

void MarkingSystemServiceServer::parse_request_to_2d_point(
  const std::shared_ptr<NarrowArea::Request>& request,
  point_2d& point)
{
   point.x = request->point.x;
   point.y = request->point.y;
   point.angle = request->point.z;
}

void MarkingSystemServiceServer::convert_pose_to_2d_point(Pose pose, point_2d& point)
{
  double PI = 3.14;
  point.x = pose.pose.position.x;
  point.y = pose.pose.position.y;
  tf2::Quaternion quat(
    pose.pose.orientation.x,
    pose.pose.orientation.y,
    pose.pose.orientation.z,
    pose.pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3 m(quat);
  m.getRPY(roll, pitch, yaw);
  point.angle = yaw * 180 / PI ;
}

bool MarkingSystemServiceServer::is_area_valid(narrow_area& area)
{
  //if user only sets point, amr so library sets narrow area is DBL_MAX
  if(area.point1_x == DBL_MAX) {
    return false;
  }
  return true;
}

bool MarkingSystemServiceServer::is_point_valid(point_2d& point)
{
  //if user only sets narrow area, amr so library sets point is DBL_MAX
  if((point.x == DBL_MAX)) {
    return false;
  }
  return true;
}
}