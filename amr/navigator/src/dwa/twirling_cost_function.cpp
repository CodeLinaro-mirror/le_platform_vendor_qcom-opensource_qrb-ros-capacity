/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "twirling_cost_function.hpp"

#include <math.h>

namespace navigator
{
TwirlingCostFunction::TwirlingCostFunction()
{
}

TwirlingCostFunction::~TwirlingCostFunction()
{
}

double TwirlingCostFunction::score_trajectory(Trajectory& traj)
{
  return fabs(traj.get_angular_velocity());
}
}  // namespace navigator