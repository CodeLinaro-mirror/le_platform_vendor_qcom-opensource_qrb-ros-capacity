// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_robot_base/odom_manager.hpp"

#include <iostream>
#include <memory>
#include <mutex>
#include <utility>

#include "motion_msg.h"
#include "qti_amr_robot_base/qrc_utils.hpp"

namespace qti_amr_robot_control
{
namespace robot_base
{
OdomManager::OdomManager()
{
  pipe_ = qrc_get_pipe(ODOM_PIPE);
  if (pipe_ == nullptr) {
    std::cerr << "get qrc pipe: " << ODOM_PIPE << " failed" << std::endl;
    return;
  }
  auto callback = [](struct qrc_pipe_s*, void* data, std::size_t, bool) {
    qrc_message_handle(data);
  };
  qrc_register_message_cb(pipe_, callback);
  sleep(3);
}

OdomManager& OdomManager::get_instance()
{
  static OdomManager instance;
  return instance;
}

void OdomManager::qrc_message_handle(void* data)
{
  auto msg = static_cast<struct motion_odom_s*>(data);
  timespec timestamp{};
  timestamp.tv_sec = msg->sec;
  timestamp.tv_nsec = msg->ns;
  switch (msg->type) {
    case odom_msg_type_e::ODOM_SPEED:
      // std::cout << "OdomManager: got speed odom message x:" << msg->x << ", z: " << msg->z
      //           << ", ts: " << msg->sec << "." << msg->ns << std::endl;
      get_instance().speed_cb_(msg->x, msg->z, timestamp);
      break;
    case odom_msg_type_e::ODOM_POSITION:
      std::cout << "OdomManager: got position odom success" << std::endl;
      get_instance().position_cb_(msg->x, msg->z, timestamp);
      break;
    default:
      std::cerr << "qrc message not valid, type: " << msg->type << std::endl;
      break;
  }
}

void OdomManager::register_speed_callback(std::function<void(float, float, timespec)> cb)
{
  speed_cb_ = std::move(cb);
}

void OdomManager::register_position_callback(std::function<void(float, float, timespec)> cb)
{
  position_cb_ = std::move(cb);
}

}  // namespace robot_base
}  // namespace qti_amr_robot_control
