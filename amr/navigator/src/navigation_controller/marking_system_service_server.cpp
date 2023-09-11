/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/marking_system_service_server.hpp"
#include <float.h>

constexpr char const * node_name = "marking_system_service_server";
constexpr char const * service_name = "marking_system";

namespace navigator
{
MarkingSystemServiceServer::MarkingSystemServiceServer(
               std::shared_ptr<TFSubscriber> & subscriber,
               std::shared_ptr<MannualMarker> & marker)
  : tf_subscriber_(subscriber), mannual_marker_(marker)
{
}

MarkingSystemServiceServer::~MarkingSystemServiceServer()
{
}

void MarkingSystemServiceServer::init_server()
{
}

void MarkingSystemServiceServer::receive_request(
    const std::shared_ptr<NarrowArea::Request> request,
    std::shared_ptr<NarrowArea::Response> response)
{
}

void MarkingSystemServiceServer::get_amr_current_position(point_2d& point)
{
}

uint8_t MarkingSystemServiceServer::parse_request_to_api(
  const std::shared_ptr<NarrowArea::Request> request)
{
  return 0;
}

uint8_t MarkingSystemServiceServer::parse_request_to_area_id(
  const std::shared_ptr<NarrowArea::Request> request)
{
  return 0;
}

void MarkingSystemServiceServer::parse_request_to_narrow_area(
  const std::shared_ptr<NarrowArea::Request>& request,
  narrow_area& area)
{
}

void MarkingSystemServiceServer::parse_request_to_2d_point(
  const std::shared_ptr<NarrowArea::Request>& request,
  point_2d& point)
{
}

void MarkingSystemServiceServer::convert_pose_to_2d_point(Pose pose, point_2d& point)
{
}

bool MarkingSystemServiceServer::is_area_valid(narrow_area& area)
{
  return true;
}

bool MarkingSystemServiceServer::is_point_valid(point_2d& point)
{
  return true;
}
}