// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__PLANNER_CONTROLLER_HPP_
#define QRB_MOTION_MANAGER__PLANNER_CONTROLLER_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/common/config_manager.hpp"
#include "qrb_motion_manager/motion_planner/planner.hpp"
#include "qrb_motion_manager/motion_planner/global_motion_planner.hpp"

namespace qrb
{
namespace motion_manager
{

class PlannerController
{
public:
  PlannerController(std::shared_ptr<ConfigManager> config_manager);

  ~PlannerController();

  bool create_planner(std::shared_ptr<MotionInfo> motion);

  bool destroy_planner();

  void update_pose(motion_pose pose);

  void register_velocity_callback(velocity_callback_func_t vel_cb);

  void register_motion_end_callback(motion_end_callback_func_t motion_end_cb);

  void register_path_callback(path_callback_func_t path_cb);


private:
  velocity_callback_func_t vel_cb_;
  motion_end_callback_func_t motion_end_cb_;
  path_callback_func_t path_cb_;

  std::shared_ptr<ConfigManager> config_manager_;
  std::shared_ptr<Planner> current_planner_;
  motion_pose current_pose_;
  std::mutex mutex_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__PLANNER_CONTROLLER_HPP_