/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */


#ifndef AMR_DAEMON_ARM_SERVICE_CLIENT_HPP_
#define AMR_DAEMON_ARM_SERVICE_CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "arm_interfaces/srv/arm_cmd.hpp"
#include "qti_arm_interfaces/srv/arm_get_mode.hpp"
#include "qti_arm_interfaces/srv/arm_set_mode.hpp"
#include "qti_arm_interfaces/srv/arm_move_tcp_pose.hpp"
#include "qti_arm_interfaces/srv/arm_get_tcp_pose.hpp"
#include "qti_arm_interfaces/srv/arm_target_reachable.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

using ArmCmd = arm_interfaces::srv::ArmCmd;
using ArmGetMode = qti_arm_interfaces::srv::ArmGetMode;
using ArmSetMode = qti_arm_interfaces::srv::ArmSetMode;
using ArmMoveTcpPose = qti_arm_interfaces::srv::ArmMoveTcpPose;
using ArmGetTcpPose = qti_arm_interfaces::srv::ArmGetTcpPose;
using ArmTargetReachable = qti_arm_interfaces::srv::ArmTargetReachable;
using namespace std;

namespace amr_daemon
{
/**
 * @enum amr_api::StatusID
 * @desc Enum class representing the changed status.
 */
enum class CmdType
{
  Record = 0, //record the information of robot & arm
  Compensate = 1, //compensate arm position
  Get = 2, //get the id list of position
  Check = 3, //Confirm if the information from a certain robot & arm exists
  Remove = 4, //remove the information of robot & arm
  Reset = 5, //Reset arm to origin position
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
  bool remove_compensated_position(uint32_t id);
  bool get_compensated_position_list(vector<uint32_t>& buf);
  bool compensate_position(uint32_t id);
  uint8_t get_arm_mode();
  bool set_arm_mode(uint8_t mode);
  bool move_arm_tcp_pose(vector<double>& pose);
  bool get_arm_tcp_pose(vector<double>& pose);
  bool arm_target_reachable(vector<double>& pose);

private:
  int8_t send_api_request(ArmCmd::Request::SharedPtr request);
  bool wait_for_service();
  int8_t send_and_wait_for_response(ArmCmd::Request::SharedPtr request);

  uint8_t send_arm_get_mode_api_request(ArmGetMode::Request::SharedPtr request);
  bool wait_for_arm_get_mode_service();
  uint8_t send_and_wait_for_arm_get_mode_response(ArmGetMode::Request::SharedPtr request);
  bool send_arm_set_mode_api_request(ArmSetMode::Request::SharedPtr request);
  bool wait_for_arm_set_mode_service();
  bool send_and_wait_for_arm_set_mode_response(ArmSetMode::Request::SharedPtr request);
  bool send_move_arm_tcp_pose_api_request(ArmMoveTcpPose::Request::SharedPtr request);
  bool wait_for_move_arm_tcp_pose_service();
  bool send_and_wait_for_move_arm_tcp_pose_response(ArmMoveTcpPose::Request::SharedPtr request);
  bool send_arm_get_tcp_pose_api_request(ArmGetTcpPose::Request::SharedPtr request);
  bool wait_for_arm_get_tcp_pose_service();
  bool send_and_wait_for_arm_get_tcp_pose_response(ArmGetTcpPose::Request::SharedPtr request);
  bool send_arm_target_reachable_api_request(ArmTargetReachable::Request::SharedPtr request);
  bool wait_for_arm_target_reachable_service();
  bool send_and_wait_for_arm_target_reachable_response(ArmTargetReachable::Request::SharedPtr request);

  void init_client();

  std::shared_ptr<rclcpp::Client<ArmCmd>> client_;
  std::shared_ptr<rclcpp::Client<ArmGetMode>> get_mode_client_;
  std::shared_ptr<rclcpp::Client<ArmSetMode>> set_mode_client_;
  std::shared_ptr<rclcpp::Client<ArmMoveTcpPose>> move_tcp_pose_client_;
  std::shared_ptr<rclcpp::Client<ArmGetTcpPose>> get_tcp_pose_client_;
  std::shared_ptr<rclcpp::Client<ArmTargetReachable>> target_reachable_client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  int8_t response_result_;
  uint8_t arm_mode_response_result_;
  bool arm_response_result_;
  vector<uint8_t> response_id_list_;
  vector<double> arm_tcp_pose_;

  rclcpp::Logger logger_{ rclcpp::get_logger("arm_service_client") };
};
}
#endif//AMR_DAEMON_ARM_SERVICE_CLIENT_HPP_
