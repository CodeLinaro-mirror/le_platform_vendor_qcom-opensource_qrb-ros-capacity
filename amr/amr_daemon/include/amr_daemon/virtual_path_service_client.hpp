/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */


#ifndef AMR_DAEMON_VIRTUAL_PATH_SERVICE_CLIENT_HPP_
#define AMR_DAEMON_VIRTUAL_PATH_SERVICE_CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "navigator_interfaces/srv/virtual_path.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

using VirtualPath = navigator_interfaces::srv::VirtualPath;
using namespace std;

namespace amr_daemon
{
/**
 * @class amr_daemon::VirtualPathServiceClient
 * @desc The VirtualPathServiceClient create service client to send requests to
 * handle position mode.
 */
class VirtualPathServiceClient : public rclcpp::Node
{
public:

  VirtualPathServiceClient();
  ~VirtualPathServiceClient();

  uint32_t add_waypoint(point_2d& point);

  bool remove_waypoint(uint32_t id);

  bool get_waypoint_id_list(vector<uint32_t>& buf);

  bool get_waypoint(uint32_t id, point_2d& point);

  bool add_virtual_path(uint32_t id, vector<uint32_t>& waypoints);

  bool remove_virtual_path(uint32_t id, vector<uint32_t>& waypoints);

  bool get_virtual_path(uint32_t id, vector<uint32_t>& waypoints);

  uint32_t add_target_waypoint(point_2d& point);

private:
  int8_t send_api_request(VirtualPath::Request::SharedPtr request);
  bool wait_for_service();
  int8_t send_and_wait_for_response(VirtualPath::Request::SharedPtr request);
  void init_client();

  std::shared_ptr<rclcpp::Client<VirtualPath>> client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  int8_t response_result_;
  vector<uint32_t> response_waypoint_id_list_;
  uint32_t response_waypoint_id_;
  point_2d response_waypoint_;
  vector<uint32_t> response_adjacent_waypoints_;

  rclcpp::Logger logger_{ rclcpp::get_logger("virtual_path_service_client") };
};
}
#endif//AMR_DAEMON_VIRTUAL_PATH_SERVICE_CLIENT_HPP_
