// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/amr_motion_controller.hpp"

namespace qrb
{
namespace arm_manager
{
AmrMotionController& AmrMotionController::get_instance()
{
  static AmrMotionController instance;
  return instance;
}

bool AmrMotionController::register_amr_motion_controller_callback(
    const std::function<bool(const AmrMotionMsg& data)>& callback)
{
  if (callback) {
    this->send_amr_motion_msg_callback_ = callback;
    return true;
  }
  return false;
}

bool AmrMotionController::control_amr_motion(const AmrMotionMsg& data)
{
  if (this->send_amr_motion_msg_callback_) {
    return this->send_amr_motion_msg_callback_(data);
  }
  return false;
}
}  // namespace arm_manager
}  // namespace qrb