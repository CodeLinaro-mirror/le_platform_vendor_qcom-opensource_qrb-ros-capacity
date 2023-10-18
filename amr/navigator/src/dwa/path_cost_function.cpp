/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_cost_function.hpp"

namespace navigator
{
PathCostFunction::PathCostFunction(DWAUtil* dwa_util)
       : dwa_util_(dwa_util),
       GridMapCostFunction(dwa_util)
{
}

PathCostFunction::PathCostFunction()
{
}

PathCostFunction::~PathCostFunction()
{
}

bool PathCostFunction::prepare()
{
  return true;
}

void PathCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}
}  // namespace navigator