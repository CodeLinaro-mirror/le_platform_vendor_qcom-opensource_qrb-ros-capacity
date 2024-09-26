// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__SYSTEM_STATUS_INTERFACE_HPP_
#define QRB_ARM_MANAGER__SYSTEM_STATUS_INTERFACE_HPP_

#include <memory>
#include "qrb_robot_arm_manager/manipulator_control_manager/manipulator_control_manager_interface.hpp"

namespace qrb
{
namespace arm_manager
{
class SystemStatusMonitorBase
{
public:
  virtual bool handle_amr_status(int state) = 0;
  virtual bool handle_manipulator_exception(ManipulatorException exception) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__SYSTEM_STATUS_INTERFACE_HPP_