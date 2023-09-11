/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef MARKING_SYSTEM_SERVICE_SERVER_HPP_
#define MARKING_SYSTEM_SERVICE_SERVER_HPP_

#include "navigation_controller/tf_subscriber.hpp"
#include "amr_interfaces/srv/narrow_area.hpp"
#include "marking_system/mannual_marker.hpp"

using NarrowArea = amr_interfaces::srv::NarrowArea;

namespace navigator
{
enum class APIID
{
  AddMarkedNarrowArea = 13,
  AddMarkedPoint = 14,
  GetMarkedNarrowAreaList = 15,
  GetMarkedPointList = 16,
  DeleteMarkedNarrowArea = 17,
  DeleteMarkedPoint = 18,
};

class StringUtil
{
public:
  static std::string api_id_to_string(int id)
  {
    std::string message;
    switch ((APIID)id) {
      case APIID::AddMarkedNarrowArea:
        message = "AddMarkedNarrowArea";
        break;
      case APIID::AddMarkedPoint:
        message = "AddMarkedPoint";
        break;
      case APIID::GetMarkedNarrowAreaList:
        message = "GetMarkedNarrowAreaList";
        break;
      case APIID::GetMarkedPointList:
        message = "GetMarkedPointList";
        break;
      case APIID::DeleteMarkedNarrowArea:
        message = "DeleteMarkedNarrowArea";
        break;
      case APIID::DeleteMarkedPoint:
        message = "DeleteMarkedPoint";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }
};

/**
 * @enum navigator::BoolValue
 * @desc Enum class representing bool value.
 */
enum class BoolValue
{
  FALSE = 0,
  TRUE = 1,
};

/**
 * @class navigation_controller::MarkingSystemServiceServer
 * @desc The MarkingSystemServiceServer create service service to receive requests
 * from amr_daemon.
 */
class MarkingSystemServiceServer
{
public:
  MarkingSystemServiceServer(
    std::shared_ptr<TFSubscriber>& subscriber,
    std::shared_ptr<MannualMarker> & marker
  );

  ~MarkingSystemServiceServer();

private:
  void init_server();

  void receive_request(const std::shared_ptr<NarrowArea::Request> request,
                       std::shared_ptr<NarrowArea::Response> response);

  void get_amr_current_position(point_2d& point);

  uint8_t parse_request_to_api(
    const std::shared_ptr<NarrowArea::Request> request);

  void parse_request_to_narrow_area(
    const std::shared_ptr<NarrowArea::Request> & request, narrow_area & area);

  void parse_request_to_2d_point(
    const std::shared_ptr<NarrowArea::Request> & request, point_2d & point);

  uint8_t parse_request_to_area_id(
    const std::shared_ptr<NarrowArea::Request> request);

  void convert_pose_to_2d_point(point_2d & point);

  bool is_area_valid(narrow_area& area);

  bool is_point_valid(point_2d& point);

  std::shared_ptr<MannualMarker> mannual_marker_;
  std::shared_ptr<TFSubscriber> tf_subscriber_;
};

}//namespace navigator

#endif//MARKING_SYSTEM_SERVICE_SERVER_HPP_
