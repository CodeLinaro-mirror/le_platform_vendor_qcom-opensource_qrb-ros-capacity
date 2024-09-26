// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_INTERFACE_HPP_
#define QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_INTERFACE_HPP_

#include "qrb_arm_manager/manipulator_control_manager/manipulator_control_manager_data_type.hpp"

namespace qrb
{
namespace arm_manager
{
class ManipulatorControlManagerBase
{
public:
  virtual bool register_manipulator_control_callback(const ManipulatorControlCallback callback) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_INTERFACE_HPP_