/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "goal_front_cost_function.hpp"

namespace navigator
{
GoalFrontCostFunction::GoalFrontCostFunction(DWAUtil* dwa_util)
       : dwa_util_(dwa_util),
       GridMapCostFunction(dwa_util)
{
}

GoalFrontCostFunction::GoalFrontCostFunction()
{
}

GoalFrontCostFunction::~GoalFrontCostFunction()
{
}

bool GoalFrontCostFunction::prepare()
{
  return true;
}

void GoalFrontCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}

}  // namespace navigator