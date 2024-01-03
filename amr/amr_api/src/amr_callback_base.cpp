/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_callback_base.hpp"


namespace amr_api
{

AMRCallbackBase::AMRCallbackBase()
{
  printf("[amr_callback_base]:Creating");
}

AMRCallbackBase::~AMRCallbackBase()
{
  printf("[amr_callback_base]:Destroying");
}

void AMRCallbackBase::motion_pose_changed(amr_pose pose)
{
  double pose_x = pose.x;
  double pose_y = pose.y;
  double angle = pose.angle;
  printf("[amr_callback_base]:motion_pose_changed, pose_x:%lf, pose_y:%lf, angle:%lf\n",
          pose_x, pose_y, angle);
}


void AMRCallbackBase::command_status_completed(Command cmd, bool result)
{
  printf("[amr_callback_base]:command_status_completed, command:%d, result:%d\n", (uint8_t)cmd, result);
}

void AMRCallbackBase::amr_status_changed(status_info info)
{
  printf("[amr_callback_base]:amr_status_changed, change id:%d\n", info.status_id);
}
}