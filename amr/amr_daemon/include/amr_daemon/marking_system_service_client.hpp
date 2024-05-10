/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_DAEMON_MARKING_SYSTEM_SERVICE_CLIENT_HPP_
#define AMR_DAEMON_MARKING_SYSTEM_SERVICE_CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/api.hpp"
#include "amr_interfaces/srv/narrow_area.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

using NarrowArea = amr_interfaces::srv::NarrowArea;
using namespace std;

namespace amr_daemon
{
/**
 * @class amr_daemon::MarkingSystemServiceClient
 * @desc The MarkingSystemServiceClient create service client to send requests to
 * record narrow area information.
 */
class MarkingSystemServiceClient : public rclcpp::Node
{
public:

  MarkingSystemServiceClient();
  ~MarkingSystemServiceClient();

  /**
   * @desc Add narrow area to the marking system
   * @param area narrow area
   * @return true or false
   */
  int8_t add_marked_narrow_area(narrow_area& area);

  int8_t add_marked_point(point_2d& point);

  /**
   * @desc Release AMR, AMR Controller stops working,
   * AmrDaemonService calls to send service request to AMR Controller.
   * @return true or false
   */
  bool get_marked_narrow_area_list(vector<double>& narrow_area);

  /**
   * @desc Enable/disable developer mode
   * AmrDaemonService calls to send service request to AMR Controller.
   * @param enable_flag ture means eanble devloper mode
   */
  bool get_marked_point_list(uint32_t id, vector<point_2d>& points);

  bool delete_marked_narrow_area(uint32_t id);

  bool delete_marked_point(point_2d& point);

  bool check_anchor_point();

private:
  int8_t send_api_request(NarrowArea::Request::SharedPtr request);
  int8_t send_api_request(
    NarrowArea::Request::SharedPtr request, vector<double>& narrow_area);
  int8_t send_api_request(
    NarrowArea::Request::SharedPtr request, vector<point_2d>& points);
  bool wait_for_service();
  int8_t send_and_wait_for_request(
    NarrowArea::Request::SharedPtr request,
    vector<double>& narrow_area,
    vector<point_2d>& points);
  void init_client();

  std::shared_ptr<rclcpp::Client<NarrowArea>> client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  int8_t response_result_;
  vector<double> narrow_area_;
  vector<point_2d> points_;
  rclcpp::Logger logger_{ rclcpp::get_logger("marking_system_service_client") };
};
}
#endif//AMR_DAEMON_MARKING_SYSTEM_SERVICE_CLIENT_HPP_
