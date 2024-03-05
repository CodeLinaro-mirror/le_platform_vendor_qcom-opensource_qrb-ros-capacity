// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROBOT_BASE__ODOM_MANAGER_HPP_
#define ROBOT_BASE__ODOM_MANAGER_HPP_

#include <functional>
#include <memory>

struct qrc_pipe_s;

namespace qti_amr_robot_control
{
namespace robot_base
{
class OdomManager
{
private:
  OdomManager();

public:
  OdomManager(const OdomManager&) = delete;
  OdomManager& operator=(const OdomManager&) = delete;
  OdomManager(const OdomManager&&) = delete;
  OdomManager& operator=(const OdomManager&&) = delete;

  static OdomManager& get_instance();

  void register_speed_callback(std::function<void(float, float, timespec)>);
  void register_position_callback(std::function<void(float, float, timespec)>);

private:
  static void qrc_message_handle(void* data);

  struct qrc_pipe_s* pipe_ = nullptr;
  std::function<void(float, float, timespec)> speed_cb_;
  std::function<void(float, float, timespec)> position_cb_;
};

}  // namespace robot_base
}  // namespace qti_amr_robot_control

#endif  // ROBOT_BASE__ODOM_MANAGER_HPP_
