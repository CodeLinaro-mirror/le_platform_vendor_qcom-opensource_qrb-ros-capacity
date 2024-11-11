// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__AMR_MOTION_CONTROLLER_HPP_
#define QRB_ARM_MANAGER__AMR_MOTION_CONTROLLER_HPP_

#include "qrb_robot_arm_manager/pose_compensation/pose_compensation_interface.hpp"

namespace qrb
{
namespace arm_manager
{
class AmrMotionController
{
private:
  AmrMotionController() {}
  AmrMotionController(const AmrMotionController&) = delete;
  AmrMotionController& operator=(const AmrMotionController&) = delete;

  std::function<bool(const AmrMotionMsg& data)> send_amr_motion_msg_callback_{ nullptr };

public:
  bool register_amr_motion_controller_callback(
      const std::function<bool(const AmrMotionMsg& data)>& callback);
  bool control_amr_motion(const AmrMotionMsg& data);

  static AmrMotionController& get_instance();
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__AMR_MOTION_CONTROLLER_HPP_
