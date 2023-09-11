/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "alignment_cost_function.hpp"

namespace navigator
{
AlignmentCostFunction::AlignmentCostFunction(DWAUtil* dwa_util)
       : dwa_util_(dwa_util),
       GridMapCostFunction(dwa_util)
{
}

AlignmentCostFunction::AlignmentCostFunction()
{
}

AlignmentCostFunction::~AlignmentCostFunction()
{
}

bool AlignmentCostFunction::prepare()
{
  return true;
}

void AlignmentCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}
}  // namespace navigator