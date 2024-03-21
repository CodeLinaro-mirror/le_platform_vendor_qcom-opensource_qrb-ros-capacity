// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROBOT_BASE__QRC_UTILS_HPP_
#define ROBOT_BASE__QRC_UTILS_HPP_

#include <iostream>

#include "qrc_msg_management.h"

namespace qti_amr_robot_control
{
namespace robot_base
{
class QrcUtils
{
public:
  static bool send_message(struct qrc_pipe_s* pipe, void* data, size_t len, bool ack = true);
  static void dump_message(void* data, size_t len);
};
}  // namespace robot_base
}  // namespace qti_amr_robot_control

#endif  // ROBOT_BASE__QRC_UTILS_HPP_