/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "goal_cost_function.hpp"

namespace navigator
{
GoalCostFunction::GoalCostFunction(DWAUtil* dwa_util)
       : dwa_util_(dwa_util),
       GridMapCostFunction(dwa_util)
{
}

GoalCostFunction::GoalCostFunction()
{
}

GoalCostFunction::~GoalCostFunction()
{
}

bool GoalCostFunction::prepare()
{
  return true;
}

void GoalCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}
}  // namespace navigator