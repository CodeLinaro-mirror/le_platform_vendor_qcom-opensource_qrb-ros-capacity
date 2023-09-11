/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_LOCAL_PATH_PLANNER_LIMITS_HPP_
#define NAVIGATOR_LOCAL_PATH_PLANNER_LIMITS_HPP_

namespace navigator
{
/**
 * @class navigator::LocalPathPlannerLimits
 * @desc This class describes the limitation parameters of robot
 */
class LocalPathPlannerLimits
{
public:
  /**
   * @desc A constructor for navigator::LocalPathPlannerLimits
   */
  LocalPathPlannerLimits();

  /**
   * @desc A destructor for navigator::LocalPathPlannerLimits class
   */
  ~LocalPathPlannerLimits();

  double max_velocity_x;
  double max_velocity_y;
  double max_velocity_theta;
  double min_velocity_x;
  double min_velocity_y;
  double min_velocity_theta;
  double acceleration_limit_x;
  double acceleration_limit_y;
  double acceleration_limit_theta;
  double min_velocity_trans;
};
}  // namespace navigator
#endif  // NAVIGATOR_LOCAL_PATH_PLANNER_LIMITS_HPP_
