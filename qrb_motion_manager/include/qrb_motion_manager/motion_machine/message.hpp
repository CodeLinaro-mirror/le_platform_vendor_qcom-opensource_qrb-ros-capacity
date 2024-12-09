// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__MESSAGE_HPP_
#define QRB_MOTION_MANAGER__MESSAGE_HPP_

#include <string>

#include "qrb_motion_manager/common/common.hpp"

namespace qrb
{
namespace motion_manager
{

class Message
{
public:
  const static int MOTION_START_COMMAND = 1;
  const static int MOTION_STOP_COMMAND = 2;
  const static int MOTION_END_COMMAND = 3;
  const static int ABNORMAL_COMMAND = 11;
  const static int NORMAL_COMMAND = 12;

  int type;
  std::shared_ptr<MotionInfo> motion_info;
  machine_command_callback_func_t cb;
  int request_id;

  static std::string msg_to_string(int msg)
  {
    std::string message;
    switch (msg) {
      case MOTION_START_COMMAND:
        message = "MOTION_START_COMMAND";
        break;
      case MOTION_STOP_COMMAND:
        message = "MOTION_STOP_COMMAND";
        break;
      case MOTION_END_COMMAND:
        message = "MOTION_END_COMMAND";
        break;
      case ABNORMAL_COMMAND:
        message = "ABNORMAL_COMMAND";
        break;
      case NORMAL_COMMAND:
        message = "NORMAL_COMMAND";
        break;
      default:
        message = "INVALID";
        break;
    }
    return message;
  }
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__MESSAGE_HPP_