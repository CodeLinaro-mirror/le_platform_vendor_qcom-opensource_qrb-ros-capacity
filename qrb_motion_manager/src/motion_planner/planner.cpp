// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_planner/planner.hpp"

namespace qrb
{
namespace motion_manager
{

Planner::Planner(
  velocity_callback_func_t velocity_cb,
  motion_end_callback_func_t motion_end,
  path_callback_func_t path_cb)
{
  std::cout << "Planner  create" << std::endl;
  velocity_cb_ = velocity_cb;
  motion_end_ = motion_end;
  path_cb_ = path_cb;
}

Planner::~Planner()
{
  std::cout << "Planner  destroy" << std::endl;
}

void Planner::start_motion_planning(std::shared_ptr<MotionInfo> global_motion)
{
}

void Planner::stop_motion_planning()
{
}

void Planner::update_pose(motion_pose pose)
{
}

}  // namespace motion_manager
}  // namespace qrb
