/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */


#ifndef ARM_SERVICE_SERVER_NODE_HPP_
#define ARM_SERVICE_SERVER_NODE_HPP_

#include <utility>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "arm_manager/arm_manager.hpp"

#include "qti_arm_interfaces/srv/arm_state.hpp"
#include "qti_arm_interfaces/srv/arm_move_j.hpp"
#include "qti_arm_interfaces/srv/arm_target_reachable.hpp"
#include "qti_arm_interfaces/srv/arm_tcp_pose.hpp"
#include "qti_arm_interfaces/srv/arm_teach_mode.hpp"

using ArmState = qti_arm_interfaces::srv::ArmState;
using ArmTeachMode = qti_arm_interfaces::srv::ArmTeachMode;
using ArmMoveJ = qti_arm_interfaces::srv::ArmMoveJ;
using ArmTcpPose = qti_arm_interfaces::srv::ArmTcpPose;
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

  rclcpp::Service<qti_arm_interfaces::srv::ArmState>::SharedPtr state_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmTeachMode>::SharedPtr teach_mode_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmMoveJ>::SharedPtr move_joint_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmTcpPose>::SharedPtr get_pose_server_;
  rclcpp::Service<qti_arm_interfaces::srv::ArmTargetReachable>::SharedPtr
                                                  target_reachable_server_;

void arm_state_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<ArmState::Request> request,
    std::shared_ptr<ArmState::Response> response);

void arm_teach_mode_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<ArmTeachMode::Request> request,
    std::shared_ptr<ArmTeachMode::Response> response);

void arm_movej_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<ArmMoveJ::Request> request,
    std::shared_ptr<ArmMoveJ::Response> response);

void arm_get_pose_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<ArmTcpPose::Request> request,
    std::shared_ptr<ArmTcpPose::Response> response);

void arm_target_reachable_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<ArmTargetReachable::Request> request,
    std::shared_ptr<ArmTargetReachable::Response> response);

};

}
}
#endif  //ARM_SERVICE_SERVER_NODE_HPP_
