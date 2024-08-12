/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef ARM_SERVICE_SERVER_NODE_HPP_
#define ARM_SERVICE_SERVER_NODE_HPP_

#include "arm_manager/arm_manager.hpp"
#include "qti_arm_interfaces/srv/arm_get_mode.hpp"
#include "qti_arm_interfaces/srv/arm_set_mode.hpp"
#include "qti_arm_interfaces/srv/arm_target_reachable.hpp"
#include "qti_arm_interfaces/srv/arm_move_tcp_pose.hpp"
#include "qti_arm_interfaces/srv/arm_get_tcp_pose.hpp"
#include "rclcpp/rclcpp.hpp"

using ArmGetMode = qti_arm_interfaces::srv::ArmGetMode;
using ArmSetMode = qti_arm_interfaces::srv::ArmSetMode;
using ArmMoveTcpPose = qti_arm_interfaces::srv::ArmMoveTcpPose;
using ArmGetTcpPose = qti_arm_interfaces::srv::ArmGetTcpPose;
using ArmTargetReachable = qti_arm_interfaces::srv::ArmTargetReachable;

namespace arm_service
{
namespace arm_ros2_control
{
using ARMManager = arm_manager::ARMManager;

class ARMRosServer
{
public:
  explicit ARMRosServer(rclcpp::Node::SharedPtr node, std::shared_ptr<ARMManager> arm_manager);

  void run();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::CallbackGroup::SharedPtr callback_group_control_;
  rclcpp::CallbackGroup::SharedPtr callback_group_misc_;

  std::shared_ptr<ARMManager> arm_manager_;

  rclcpp::Service<qti_arm_interfaces::srv::ArmGetMode>::SharedPtr get_mode_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmSetMode>::SharedPtr set_mode_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmMoveTcpPose>::SharedPtr move_tcp_pose_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmGetTcpPose>::SharedPtr get_tcp_pose_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmTargetReachable>::SharedPtr target_reachable_server_;

  void arm_state_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<ArmGetMode::Request> request,
      std::shared_ptr<ArmGetMode::Response> response);

  void arm_control_mode_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<ArmSetMode::Request> request,
      std::shared_ptr<ArmSetMode::Response> response);

  void arm_movej_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<ArmMoveTcpPose::Request> request,
      std::shared_ptr<ArmMoveTcpPose::Response> response);

  void arm_get_pose_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<ArmGetTcpPose::Request> request,
      std::shared_ptr<ArmGetTcpPose::Response> response);

  void arm_target_reachable_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<ArmTargetReachable::Request> request,
      std::shared_ptr<ArmTargetReachable::Response> response);
};

}  // namespace arm_ros2_control
}  // namespace arm_service
#endif  // ARM_SERVICE_SERVER_NODE_HPP_
