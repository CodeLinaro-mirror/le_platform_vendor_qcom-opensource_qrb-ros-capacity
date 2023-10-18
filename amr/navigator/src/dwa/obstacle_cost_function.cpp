/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "obstacle_cost_function.hpp"


namespace navigator
{
ObstacleCostFunction::ObstacleCostFunction(DWAUtil* dwa_util)
       : dwa_util_(dwa_util),
       GridMapCostFunction(dwa_util)
{
}

ObstacleCostFunction::ObstacleCostFunction()
{
}

ObstacleCostFunction::~ObstacleCostFunction()
{
}

bool ObstacleCostFunction::prepare()
{
  return true;
}

void ObstacleCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}

double ObstacleCostFunction::score_trajectory(Trajectory& traj)
{
  return 0;
}
void ObstacleCostFunction::print_binary_map()
{
}
}  // namespace navigator
