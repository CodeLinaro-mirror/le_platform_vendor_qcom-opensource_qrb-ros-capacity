/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/position_mode_service_server.hpp"
#include <float.h>

constexpr char const * node_name = "position_mode_service_server";
constexpr char const * service_name = "position_mode";

using namespace std::placeholders;
namespace navigator
{
PositionModeServiceServer::PositionModeServiceServer(
               std::shared_ptr<ReducedTwistServiceClient>& reduced_twist)
  : Node(node_name), reduced_twist_(reduced_twist)
{
  RCLCPP_INFO(logger_, "Creating");
  init_server();
}

PositionModeServiceServer::~PositionModeServiceServer()
{
  RCLCPP_INFO(logger_, "Destroying");
}

void PositionModeServiceServer::init_server()
{
  service_ = this->create_service<PositionMode>(
    service_name,
    std::bind(&PositionModeServiceServer::receive_request,
    this,
    _1,
    _2));
}

void PositionModeServiceServer::update_current_point(point_2d& current_point)
{
  RCLCPP_DEBUG(logger_, "update current point");
  acquire_point_lock();
  current_point_.x = current_point.x;
  current_point_.y = current_point.y;
  current_point_.angle = current_point.angle;
  release_point_lock();
}

void PositionModeServiceServer::get_current_point(point_2d& current_point)
{
  acquire_point_lock();
  current_point.x = current_point_.x;
  current_point.y = current_point_.y;
  current_point.angle = current_point_.angle;
  release_point_lock();
}

void PositionModeServiceServer::acquire_point_lock()
{
  point_mtx_.lock();
}

void PositionModeServiceServer::release_point_lock()
{
  point_mtx_.unlock();
}

void PositionModeServiceServer::receive_request(
    const std::shared_ptr<PositionMode::Request> request,
    std::shared_ptr<PositionMode::Response> response)
{
  uint8_t api_id = request->api_id;
  RCLCPP_INFO(logger_, "api id: %s", StringUtil::api_id_to_string(api_id).c_str());

  if (reduced_twist_ == nullptr) {
    RCLCPP_ERROR(logger_, "reduced_twist is nullptr");
    return;
  }

  switch ((APIID)api_id) {
    case APIID::ChangeMode:
    {
      uint8_t mode = request->mode;
      bool res = reduced_twist_->change_mode(mode);
      RCLCPP_INFO(logger_, "change mode = %d", res);
      response->result = res;
      break;
    }
    case APIID::AdjustAngle:
    {
      double angle = request->angle;
      point_2d current_point;
      get_current_point(current_point);
      double target_angle = current_point.angle + angle;
      double tmp = target_angle;
      if (tmp > M_PI) {
        target_angle = tmp - 2 * M_PI;
      } else if (tmp < -M_PI) {
        target_angle = 2 * M_PI + tmp;
      }
      bool res = reduced_twist_->adjust_angle(angle, target_angle);
      RCLCPP_INFO(logger_, "adjust angle = %d", res);
      response->result = res;
      break;
      break;
    }
    case APIID::AdjustLinearOdom:
    {
      double odom = request->linear_odom;
      point_2d current_point;
      get_current_point(current_point);
      point_2d target_point;
      target_point.x = current_point.x + odom * cos(current_point.angle);
      target_point.y = current_point.y + odom * sin(current_point.angle);
      target_point.angle = current_point.angle;
      bool res = reduced_twist_->adjust_linear_odom(odom, target_point);
      RCLCPP_INFO(logger_, "adjust linear odom = %d", res);
      response->result = res;
      break;
      break;
    }
    default:
      RCLCPP_INFO(logger_, "api id is error");
      break;
  }
}
}