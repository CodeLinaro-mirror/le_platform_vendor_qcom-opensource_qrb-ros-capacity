/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_DAEMON_POSITION_MODE_SERVICE_CLIENT_HPP_
#define AMR_DAEMON_POSITION_MODE_SERVICE_CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "navigator_interfaces/srv/position_mode.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

using PositionMode = navigator_interfaces::srv::PositionMode;
using namespace std;

namespace amr_daemon
{
/**
 * @class amr_daemon::PositionModeServiceClient
 * @desc The PositionModeServiceClient create service client to send requests to
 * handle position mode.
 */
class PositionModeServiceClient : public rclcpp::Node
{
public:

  PositionModeServiceClient();
  ~PositionModeServiceClient();

  bool change_mode(uint8_t mode);

  bool adjust_angle(double angle);

  bool adjust_linear_odom(double odom);

private:
  int8_t send_api_request(PositionMode::Request::SharedPtr request);
  bool wait_for_service();
  int8_t send_and_wait_for_request(PositionMode::Request::SharedPtr request);
  void init_client();

  std::shared_ptr<rclcpp::Client<PositionMode>> client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  int8_t response_result_;

  rclcpp::Logger logger_{ rclcpp::get_logger("postion_mode_service_client") };
};
}
#endif//AMR_DAEMON_POSITION_MODE_SERVICE_CLIENT_HPP_
