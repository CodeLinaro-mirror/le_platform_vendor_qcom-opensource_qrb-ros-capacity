// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__ROTATION_TRACER_HPP_
#define QRB_MOTION_MANAGER__ROTATION_TRACER_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/common/config_manager.hpp"

namespace qrb
{
namespace motion_manager
{

class RotationTracer
{
public:
  RotationTracer(velocity_callback_func_t velocity_cb,
                 motion_pose pose,
                 std::shared_ptr<ConfigManager> config_manager);

  ~RotationTracer();

  bool trace_rotation_motion(double angle,
                             bool end_path,
                             VELOCITY_LEVEL velocity_level);

  void update_pose(motion_pose pose);

  void stop_running();

private:
  motion_pose get_pose();

  velocity_callback_func_t velocity_cb_;
  motion_pose current_pose_;
  std::shared_ptr<ConfigManager> config_manager_;
  bool running_;
  std::mutex mutex_;
  bool log_debug_ = true;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__ROTATION_TRACER_HPP_