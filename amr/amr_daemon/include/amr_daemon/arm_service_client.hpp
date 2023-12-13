/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */


#ifndef AMR_DAEMON_ARM_SERVICE_CLIENT_HPP_
#define AMR_DAEMON_ARM_SERVICE_CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "navigator_interfaces/srv/arm_cmd.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

using ArmCmd = navigator_interfaces::srv::ArmCmd;
using namespace std;

namespace amr_daemon
{
/**
 * @enum amr_api::StatusID
 * @desc Enum class representing the changed status.
 */
enum class CmdType
{
  Record = 1, //record the information of robot & arm
  Compensate = 2, //compensate arm position
};

/**
 * @class amr_daemon::ArmServiceClient
 * @desc The ArmServiceClient create service client to send requests to
 * handle arm command.
 */
class ArmServiceClient : public rclcpp::Node
{
public:

  ArmServiceClient();
  ~ArmServiceClient();

  bool record_compensated_position(uint32_t id);
  bool compensate_position(uint32_t id);

private:
  int8_t send_api_request(ArmCmd::Request::SharedPtr request);
  bool wait_for_service();
  int8_t send_and_wait_for_response(ArmCmd::Request::SharedPtr request);
  void init_client();

  std::shared_ptr<rclcpp::Client<ArmCmd>> client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  int8_t response_result_;

  rclcpp::Logger logger_{ rclcpp::get_logger("arm_service_client") };
};
}
#endif//AMR_DAEMON_ARM_SERVICE_CLIENT_HPP_
