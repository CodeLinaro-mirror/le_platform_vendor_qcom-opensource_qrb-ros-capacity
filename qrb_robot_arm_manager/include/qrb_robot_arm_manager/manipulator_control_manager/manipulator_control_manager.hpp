// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_HPP_
#define QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_HPP_

#include <memory>
#include <functional>
#include <mutex>
#include <variant>

#include "manipulator_control_manager/manipulator_control_manager_interface.hpp"

namespace qrb
{
namespace arm_manager
{

constexpr std::chrono::milliseconds default_wait_ms(5000);

class ManipulatorControlManager : public ManipulatorControlManagerBase
{
private:
  ManipulatorControlManager() {}
  ManipulatorControlManager(const ManipulatorControlManager&) = delete;
  ManipulatorControlManager& operator=(const ManipulatorControlManager&) = delete;

  std::mutex mode_lock_;
  ManipulatorControlMode manipulator_mode_{ ManipulatorControlMode::CONTROLLING };
  ManipulatorControlCallback manipulator_control_callback_;

public:
  bool register_manipulator_control_callback(const ManipulatorControlCallback callback);
  ManipulatorControlMode get_manipulator_control_manager_mode();

  bool get_control_mode(ManipulatorGetControlMode& data,
                        std::chrono::milliseconds wait_ms = default_wait_ms);
  bool set_control_mode(ManipulatorSetControlMode& data,
                        std::chrono::milliseconds wait_ms = default_wait_ms);
  bool get_joint_pose(ManipulatorGetJointPose& data,
                      std::chrono::milliseconds wait_ms = default_wait_ms);
  bool move_joint_pose(ManipulatorMoveJointPose& data,
                       std::chrono::milliseconds wait_ms = default_wait_ms);
  bool get_tcp_pose(ManipulatorGetTcpPose& data,
                    std::chrono::milliseconds wait_ms = default_wait_ms);
  bool move_tcp_pose(ManipulatorMoveTcpPose& data,
                     std::chrono::milliseconds wait_ms = default_wait_ms);
  bool check_target_reachable(ManipulatorTargetReachable& data,
                              std::chrono::milliseconds wait_ms = default_wait_ms);
  bool get_claw_status(ManipulatorClawGetStatus& data,
                       std::chrono::milliseconds wait_ms = default_wait_ms);
  bool control_claw(ManipulatorClawControl& data,
                    std::chrono::milliseconds wait_ms = default_wait_ms);

  void handle_manipulator_error();
  static ManipulatorControlManager& get_instance();
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__MANIPULATOR_CONTROL_HPP_
