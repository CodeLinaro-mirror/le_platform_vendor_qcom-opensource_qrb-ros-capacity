// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__PLANNER_HPP_
#define QRB_MOTION_MANAGER__PLANNER_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/motion_planner/planner.hpp"

namespace qrb
{
namespace motion_manager
{

class Planner
{
public:
  Planner(velocity_callback_func_t velocity_cb,
          motion_end_callback_func_t motion_end,
          path_callback_func_t path_cb);

  ~Planner();

  virtual  void start_motion_planning(std::shared_ptr<MotionInfo> global_motion);

  virtual  void stop_motion_planning();

  virtual  void update_pose(motion_pose pose);

protected:
  velocity_callback_func_t velocity_cb_;
  motion_end_callback_func_t motion_end_;
  path_callback_func_t path_cb_;

private:
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__PLANNER_HPP_