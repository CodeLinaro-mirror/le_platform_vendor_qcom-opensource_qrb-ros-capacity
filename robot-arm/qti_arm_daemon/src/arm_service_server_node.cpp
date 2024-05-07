/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "arm_daemon/arm_service_server_node.hpp"

constexpr char const* get_mode_service_name = "arm_get_mode";
constexpr char const* set_mode_service_name = "arm_set_mode";
constexpr char const* move_tcp_pose_service_name = "arm_move_tcp_pose";
constexpr char const* get_tcp_pose_service_name = "arm_get_tcp_pose";
constexpr char const* target_reachable_service_name = "arm_target_reachable";

using namespace std::placeholders;

namespace arm_service
{
namespace arm_ros2_control
{
ARMRosServer::ARMRosServer(rclcpp::Node::SharedPtr node, std::shared_ptr<ARMManager> arm_manager)
  : node_(std::move(node)), arm_manager_(std::move(arm_manager))
{
}

void ARMRosServer::run()
{
  RCLCPP_INFO(node_->get_logger(), "ARMRosServer: start running...");

  /* init service */
  callback_group_misc_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  callback_group_control_ =
      node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  get_mode_server_ = node_->create_service<ArmGetMode>(get_mode_service_name,
      std::bind(&ARMRosServer::arm_state_callback, this, _1, _2, _3),
      rmw_qos_profile_services_default, callback_group_misc_);

  set_mode_server_ = node_->create_service<ArmSetMode>(set_mode_service_name,
      std::bind(&ARMRosServer::arm_control_mode_callback, this, _1, _2, _3),
      rmw_qos_profile_services_default, callback_group_misc_);

  move_tcp_pose_server_ = node_->create_service<ArmMoveTcpPose>(move_tcp_pose_service_name,
      std::bind(&ARMRosServer::arm_movej_callback, this, _1, _2, _3),
      rmw_qos_profile_services_default, callback_group_control_);

  get_tcp_pose_server_ = node_->create_service<ArmGetTcpPose>(get_tcp_pose_service_name,
      std::bind(&ARMRosServer::arm_get_pose_callback, this, _1, _2, _3),
      rmw_qos_profile_services_default, callback_group_misc_);

  target_reachable_server_ =
      node_->create_service<ArmTargetReachable>(target_reachable_service_name,
          std::bind(&ARMRosServer::arm_target_reachable_callback, this, _1, _2, _3),
          rmw_qos_profile_services_default, callback_group_misc_);
}

void ARMRosServer::arm_state_callback(const std::shared_ptr<rmw_request_id_t> /**request_header**/,
    const std::shared_ptr<ArmGetMode::Request> /**request**/,
    std::shared_ptr<ArmGetMode::Response> response)
{
  arm_service::arm_manager::arm_control_mode_e mode;

  // check if connected
  mode = arm_manager_->arm_get_mode();
  response->result = (int)mode;
  RCLCPP_INFO(node_->get_logger(), "ARMRosServer: state: %u", response->result);
}

void ARMRosServer::arm_control_mode_callback(const std::shared_ptr<rmw_request_id_t> /**request_header**/,
    const std::shared_ptr<ArmSetMode::Request> request,
    std::shared_ptr<ArmSetMode::Response> response)
{
  int control_mode = request->control_mode;
  bool result = false;

  result = arm_manager_->arm_set_mode((arm_service::arm_manager::arm_control_mode_e)control_mode);

  response->result = result;
  RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm set control mode executed");
}

void ARMRosServer::arm_movej_callback(const std::shared_ptr<rmw_request_id_t> /**request_header**/,
    const std::shared_ptr<ArmMoveTcpPose::Request> request,
    std::shared_ptr<ArmMoveTcpPose::Response> response)
{
  std::map<std::string, double> arm_pose;
  bool result = false;

  arm_pose["x"] = request->x;
  arm_pose["y"] = request->y;
  arm_pose["z"] = request->z;
  arm_pose["rx"] = request->rx;
  arm_pose["ry"] = request->ry;
  arm_pose["rz"] = request->rz;

  if (arm_manager_->arm_is_connected()) {
    /* arm move joint  */
    result = arm_manager_->arm_move_tcp_pose(arm_pose);
  } else {
    RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm connect failed");
  }

  response->result = result;
  RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm move joint executed result=%d", result);
}

void ARMRosServer::arm_get_pose_callback(const std::shared_ptr<rmw_request_id_t> /**request_header**/,
    const std::shared_ptr<ArmGetTcpPose::Request> /**request**/,
    std::shared_ptr<ArmGetTcpPose::Response> response)
{
  std::map<std::string, double> arm_pose;

  if (arm_manager_->arm_is_connected()) {
    /* get arm joint pose */
    arm_pose = arm_manager_->arm_get_tcp_pose();
  } else {
    RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm connect failed");
    return;
  }

  if (arm_pose.find("x") != arm_pose.end()) {
    response->x = arm_pose.at("x");
  }

  if (arm_pose.find("y") != arm_pose.end()) {
    response->y = arm_pose.at("y");
  }

  if (arm_pose.find("z") != arm_pose.end()) {
    response->z = arm_pose.at("z");
  }

  if (arm_pose.find("rx") != arm_pose.end()) {
    response->rx = arm_pose.at("rx");
  }

  if (arm_pose.find("ry") != arm_pose.end()) {
    response->ry = arm_pose.at("ry");
  }

  if (arm_pose.find("rz") != arm_pose.end()) {
    response->rz = arm_pose.at("rz");
  }

  RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm get joint executed");
}

void ARMRosServer::arm_target_reachable_callback(
    const std::shared_ptr<rmw_request_id_t> /**request_header**/,
    const std::shared_ptr<ArmTargetReachable::Request> request,
    std::shared_ptr<ArmTargetReachable::Response> response)
{
  std::map<std::string, double> arm_target_pose;
  bool result = false;

  arm_target_pose["x"] = request->x;
  arm_target_pose["y"] = request->y;
  arm_target_pose["z"] = request->z;
  arm_target_pose["rx"] = request->rx;
  arm_target_pose["ry"] = request->ry;
  arm_target_pose["rz"] = request->rz;

  if (arm_manager_->arm_is_connected()) {
    /* get arm joint pose  */
    result = arm_manager_->arm_target_reachable(arm_target_pose);
  } else {
    RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm connect failed");
  }

  response->result = result;
  RCLCPP_INFO(node_->get_logger(), "ARMRosServer: arm target reachable executed result=%d", result);
}

}  // namespace arm_ros2_control
}  // namespace arm_service
