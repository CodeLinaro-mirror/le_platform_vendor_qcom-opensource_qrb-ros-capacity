/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef ARM_LEBAI_HPP_
#define ARM_LEBAI_HPP_

#include <lebai/robot.hh>

#include "arm_manager/arm_manager.hpp"

namespace arm_service
{
namespace arm_manager
{
class ARMLebai : public ARMManager
{
public:
  ARMLebai();
  ARMLebai(const ARMLebai&) = delete;
  ARMLebai& operator=(const ARMLebai&) = delete;
  ARMLebai(const ARMLebai&&) = delete;
  ARMLebai& operator=(const ARMLebai&&) = delete;

  virtual ~ARMLebai() {}

  bool arm_init(const std::string ip) override;
  bool arm_is_connected() override;
  enum arm_control_mode_e arm_get_mode() override;
  bool arm_set_mode(const enum arm_control_mode_e mode) override;
  bool arm_move_tcp_pose(const std::map<std::string, double>& pose) override;
  std::vector<double> arm_get_joint_positions() override;
  std::map<std::string, double> arm_get_tcp_pose() override;
  bool arm_target_reachable(const std::map<std::string, double>& pose) override;
  void arm_release() override;

private:
  std::shared_ptr<lebai::l_master::Robot> lebai_sdk_;
  
  enum arm_control_mode_e lebai_mode_;
};

}  // namespace arm_manager
}  // namespace arm_service

#endif  // ARM_LEBAI_HPP_
