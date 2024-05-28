/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/arm_service_client.hpp"

constexpr char const * node_name = "arm_service_client";
constexpr char const * service_name = "station_id";
constexpr char const * arm_set_mode_service_name = "arm_set_mode";
constexpr char const * arm_get_mode_service_name = "arm_get_mode";
constexpr char const * arm_move_tcp_pose_service_name = "arm_move_tcp_pose";
constexpr char const * arm_get_tcp_pose_service_name = "arm_get_tcp_pose";
constexpr char const * arm_target_reachable_service_name = "arm_target_reachable";

namespace amr_daemon
{
ArmServiceClient::ArmServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
  init_client();
}

ArmServiceClient::~ArmServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool ArmServiceClient::record_compensated_position(uint32_t id)
{
  RCLCPP_INFO(logger_, "record_compensated_position");
  auto request = std::make_shared<ArmCmd::Request>();
  request->station_id = id;
  request->command_type = (uint8_t)CmdType::Record;

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

bool ArmServiceClient::remove_compensated_position(uint32_t id)
{
  RCLCPP_INFO(logger_, "remove_compensated_position");
  auto request = std::make_shared<ArmCmd::Request>();
  request->station_id = id;
  request->command_type = (uint8_t)CmdType::Remove;

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

bool ArmServiceClient::get_compensated_position_list(vector<uint32_t>& buf)
{
  RCLCPP_INFO(logger_, "get_compensated_position_list");
  auto request = std::make_shared<ArmCmd::Request>();
  request->command_type = (uint8_t)CmdType::Get;
  response_id_list_.clear();

  if(send_api_request(request) == 0) {
    return false;
  }

  buf.assign(response_id_list_.begin(), response_id_list_.end());
  return true;
}

bool ArmServiceClient::compensate_position(uint32_t id)
{
  RCLCPP_INFO(logger_, "compensate_position");
  auto request = std::make_shared<ArmCmd::Request>();
  request->station_id = id;
  request->command_type = (uint8_t)CmdType::Compensate;

  if(send_api_request(request) == 0) {
    return false;
  }
  return true;
}

uint8_t ArmServiceClient::get_arm_mode()
{
  RCLCPP_INFO(logger_, "get_arm_mode");
  auto request = std::make_shared<ArmGetMode::Request>();

  return send_arm_get_mode_api_request(request);
}

bool ArmServiceClient::set_arm_mode(uint8_t mode)
{
  RCLCPP_INFO(logger_, "set_arm_mode");
  auto request = std::make_shared<ArmSetMode::Request>();
  request->mode = mode;

  return send_arm_set_mode_api_request(request);
}

bool ArmServiceClient::move_arm_tcp_pose(vector<double>& pose)
{
  RCLCPP_INFO(logger_, "move_arm_tcp_pose");
  if (pose.size() != 6) {
    RCLCPP_INFO(logger_, "arm tcp pose is invalid");
    return false;
  }
  auto request = std::make_shared<ArmMoveTcpPose::Request>();
  request->x = pose[0];
  request->y = pose[1];
  request->z = pose[2];
  request->rx = pose[3];
  request->ry = pose[4];
  request->rz = pose[5];

  return send_move_arm_tcp_pose_api_request(request);
}

bool ArmServiceClient::get_arm_tcp_pose(vector<double>& pose)
{
  RCLCPP_INFO(logger_, "get_arm_tcp_pose");
  auto request = std::make_shared<ArmGetTcpPose::Request>();
  arm_tcp_pose_.clear();

  if(!send_arm_get_tcp_pose_api_request(request)) {
    return false;
  }

  pose.assign(arm_tcp_pose_.begin(), arm_tcp_pose_.end());
  return true;
}

bool ArmServiceClient::arm_target_reachable(vector<double>& pose)
{
  RCLCPP_INFO(logger_, "arm_target_reachable");
  if (pose.size() != 6) {
    RCLCPP_INFO(logger_, "arm tcp pose is invalid");
    return false;
  }
  auto request = std::make_shared<ArmTargetReachable::Request>();
  request->x = pose[0];
  request->y = pose[1];
  request->z = pose[2];
  request->rx = pose[3];
  request->ry = pose[4];
  request->rz = pose[5];

  return send_arm_target_reachable_api_request(request);
}

int8_t ArmServiceClient::send_api_request(ArmCmd::Request::SharedPtr request)
{
  if (!wait_for_service()) {
    return false;
  }

  return send_and_wait_for_response(request);
}

bool ArmServiceClient::wait_for_service()
{
  // wait for connectting service
  while (!client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

int8_t ArmServiceClient::send_and_wait_for_response(
  ArmCmd::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmCmd>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d", result->result);
    response_result_ = result->result;
    if(result->ids.size() != 0) {
      response_id_list_.assign(result->ids.begin(), result->ids.end());
    }

    cv_.notify_one();
  };

  auto future_result = client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (response_result_ > 0) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return response_result_;
}

uint8_t ArmServiceClient::send_arm_get_mode_api_request(ArmGetMode::Request::SharedPtr request)
{
  if (!wait_for_arm_get_mode_service()) {
    return 0;
  }

  return send_and_wait_for_arm_get_mode_response(request);
}

bool ArmServiceClient::wait_for_arm_get_mode_service()
{
  uint32_t wait = 0;
  // wait for connectting service
  while (!get_mode_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

uint8_t ArmServiceClient::send_and_wait_for_arm_get_mode_response(
  ArmGetMode::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmGetMode>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "arm_mode_response_result=%d", result->result);
    arm_mode_response_result_ = result->result;

    cv_.notify_one();
  };

  auto future_result = get_mode_client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (arm_mode_response_result_ > 0) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return arm_mode_response_result_;
}

bool ArmServiceClient::send_arm_set_mode_api_request(ArmSetMode::Request::SharedPtr request)
{
  if (!wait_for_arm_set_mode_service()) {
    return false;
  }

  return send_and_wait_for_arm_set_mode_response(request);
}

bool ArmServiceClient::wait_for_arm_set_mode_service()
{
  uint32_t wait = 0;
  // wait for connectting service
  while (!set_mode_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

bool ArmServiceClient::send_and_wait_for_arm_set_mode_response(
  ArmSetMode::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmSetMode>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d", result->result);
    arm_response_result_ = result->result;

    cv_.notify_one();
  };

  auto future_result = set_mode_client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (arm_response_result_) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return arm_response_result_;
}

bool ArmServiceClient::send_move_arm_tcp_pose_api_request(ArmMoveTcpPose::Request::SharedPtr request)
{
  if (!wait_for_move_arm_tcp_pose_service()) {
    return false;
  }

  return send_and_wait_for_move_arm_tcp_pose_response(request);
}

bool ArmServiceClient::wait_for_move_arm_tcp_pose_service()
{
  uint32_t wait = 0;
  // wait for connectting service
  while (!move_tcp_pose_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

bool ArmServiceClient::send_and_wait_for_move_arm_tcp_pose_response(
  ArmMoveTcpPose::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmMoveTcpPose>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d", result->result);
    arm_response_result_ = result->result;
    cv_.notify_one();
  };

  auto future_result = move_tcp_pose_client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (arm_response_result_) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return arm_response_result_;
}

bool ArmServiceClient::send_arm_get_tcp_pose_api_request(ArmGetTcpPose::Request::SharedPtr request)
{
  if (!wait_for_arm_get_tcp_pose_service()) {
    return false;
  }

  return send_and_wait_for_arm_get_tcp_pose_response(request);
}

bool ArmServiceClient::wait_for_arm_get_tcp_pose_service()
{
  uint32_t wait = 0;
  // wait for connectting service
  while (!get_tcp_pose_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

bool ArmServiceClient::send_and_wait_for_arm_get_tcp_pose_response(
  ArmGetTcpPose::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmGetTcpPose>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    arm_tcp_pose_.push_back(result->x);
    arm_tcp_pose_.push_back(result->y);
    arm_tcp_pose_.push_back(result->z);
    arm_tcp_pose_.push_back(result->rx);
    arm_tcp_pose_.push_back(result->ry);
    arm_tcp_pose_.push_back(result->rz);
    if ((result->x == 0) && (result->y == 0) && (result->z == 0) &&
        (result->rx == 0) && (result->ry == 0) && (result->rz == 0)) {
      arm_response_result_ = false;
    } else {
      arm_response_result_ = true;
    }

    cv_.notify_one();
  };

  auto future_result = get_tcp_pose_client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (arm_response_result_) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return arm_response_result_;
}

bool ArmServiceClient::send_arm_target_reachable_api_request(ArmTargetReachable::Request::SharedPtr request)
{
  if (!wait_for_arm_target_reachable_service()) {
    return false;
  }

  return send_and_wait_for_arm_target_reachable_response(request);
}

bool ArmServiceClient::wait_for_arm_target_reachable_service()
{
  uint32_t wait = 0;
  // wait for connectting service
  while (!target_reachable_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

bool ArmServiceClient::send_and_wait_for_arm_target_reachable_response(
  ArmTargetReachable::Request::SharedPtr request)
{
  using ServiceResponseFuture = rclcpp::Client<ArmTargetReachable>::SharedFuture;
  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::unique_lock<std::mutex> lck(mtx_);
    auto result = future.get();

    RCLCPP_INFO(logger_, "result=%d", result->result);
    arm_response_result_ = result->result;

    cv_.notify_one();
  };

  auto future_result = target_reachable_client_->async_send_request(request, response_received_callback);
  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);

  if (arm_response_result_) {
    RCLCPP_INFO(logger_, "api is excuted successful");
  } else {
    RCLCPP_ERROR(logger_, "api is excuted failed");
  }

  return arm_response_result_;
}

void ArmServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");
  client_ = this->create_client<ArmCmd>(service_name);
  get_mode_client_ = this->create_client<ArmGetMode>(arm_get_mode_service_name);
  set_mode_client_ = this->create_client<ArmSetMode>(arm_set_mode_service_name);
  move_tcp_pose_client_ = this->create_client<ArmMoveTcpPose>(arm_move_tcp_pose_service_name);
  get_tcp_pose_client_ = this->create_client<ArmGetTcpPose>(arm_get_tcp_pose_service_name);
  target_reachable_client_ = this->create_client<ArmTargetReachable>(arm_target_reachable_service_name);
}
}