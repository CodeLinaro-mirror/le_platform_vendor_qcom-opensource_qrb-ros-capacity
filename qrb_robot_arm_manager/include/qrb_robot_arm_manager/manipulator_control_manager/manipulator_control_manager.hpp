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
#define DEFAULT_WAIT_TIME_MS 1000

class ManipulatorControlManager : public ManipulatorControlManagerBase
{
private:
  ManipulatorControlManager() {}
  ManipulatorControlManager(const ManipulatorControlManager&) = delete;
  ManipulatorControlManager& operator=(const ManipulatorControlManager&) = delete;

  std::mutex state_machine_lock_;
  ManipulatorControlMode manipulator_mode_{ ManipulatorControlMode::OFFLINE };
  ManipulatorControlCallback manipulator_control_callback_;

public:
  bool register_manipulator_control_callback(const ManipulatorControlCallback callback);
  ManipulatorControlMode get_manipulator_control_manager_mode();

  bool get_control_mode(ManipulatorGetControlMode&);
  bool set_control_mode(ManipulatorSetControlMode&);
  bool get_joint_pose(ManipulatorGetJointPose&);
  bool move_joint_pose(ManipulatorMoveJointPose&);
  bool get_tcp_pose(ManipulatorGetTcpPose&);
  bool move_tcp_pose(ManipulatorMoveTcpPose&);
  bool check_target_reachable(ManipulatorTargetReachable&);
  bool get_claw_status(ManipulatorClawGetStatus&);
  bool control_claw(ManipulatorClawControl&);

  void handle_manipulator_error();
  static ManipulatorControlManager& get_instance();
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__MANIPULATOR_CONTROL_HPP_
