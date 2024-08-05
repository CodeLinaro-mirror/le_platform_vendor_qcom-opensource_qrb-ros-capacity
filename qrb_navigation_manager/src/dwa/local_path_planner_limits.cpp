/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "local_path_planner_limits.hpp"

namespace qrb
{
namespace navigation_manager
{

LocalPathPlannerLimits::LocalPathPlannerLimits()
{
  max_velocity_x = 0.2;
  max_velocity_y = 0;
  max_velocity_theta = 0.5;
  min_velocity_x = 0;
  min_velocity_y = 0;
  min_velocity_theta = -1 * max_velocity_theta;
  acceleration_limit_x = 1.0;
  acceleration_limit_y = 1.0;
  acceleration_limit_theta = 0.5;
  min_velocity_trans = 1.0;
}

LocalPathPlannerLimits::~LocalPathPlannerLimits() {}

}  // namespace navigation_manager
}  // namespace qrb
