/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_LOCAL_PATH_PLANNER_LIMITS_HPP_
#define NAVIGATION_MANAGER_LOCAL_PATH_PLANNER_LIMITS_HPP_

namespace qrb
{
namespace navigation_manager
{
/**
 * @class navigation_manager::LocalPathPlannerLimits
 * @desc This class describes the limitation parameters of robot
 */
class LocalPathPlannerLimits
{
public:
  /**
   * @desc A constructor for navigation_manager::LocalPathPlannerLimits
   */
  LocalPathPlannerLimits();

  /**
   * @desc A destructor for navigation_manager::LocalPathPlannerLimits class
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
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_LOCAL_PATH_PLANNER_LIMITS_HPP_
