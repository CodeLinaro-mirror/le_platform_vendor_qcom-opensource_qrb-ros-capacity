/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef ARM_MANAGER_HPP_
#define ARM_MANAGER_HPP_

#include <map>
#include <vector>

namespace arm_service
{
namespace arm_manager
{
enum arm_control_mode_e
{
  ARM_OFFLINE = 0,
  ARM_CONTROLLING,
  ARM_TEACHNING,
};

class ARMManager
{
public:
  ARMManager();
  ARMManager(const ARMManager&) = delete;
  ARMManager& operator=(const ARMManager&) = delete;
  ARMManager(const ARMManager&&) = delete;
  ARMManager& operator=(const ARMManager&&) = delete;

  virtual ~ARMManager() {}

  virtual bool arm_init(const std::string ip) = 0;
  virtual bool arm_is_connected() = 0;
  virtual enum arm_control_mode_e arm_get_mode() = 0;
  virtual bool arm_set_mode(const enum arm_control_mode_e mode) = 0;
  virtual bool arm_move_tcp_pose(const std::map<std::string, double>& pose) = 0;
  virtual std::vector<double> arm_get_joint_positions() = 0;
  virtual std::map<std::string, double> arm_get_tcp_pose() = 0;
  virtual bool arm_target_reachable(const std::map<std::string, double>& pose) = 0;
  virtual void arm_release() = 0;
};
}  // namespace arm_manager
}  // namespace arm_service

#endif  // ARM_MANAGER_HPP_
