/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "oscillation_cost_function.hpp"
#include <cmath>

namespace navigator
{
OscillationCostFunction::OscillationCostFunction()
{
}

OscillationCostFunction::~OscillationCostFunction()
{
}

double OscillationCostFunction::score_trajectory(Trajectory& traj)
{
  return 0.0;
}

void OscillationCostFunction::set_oscillation_reset_distance(double distance, double angle)
{
}

void OscillationCostFunction::update_oscillation_flags(point_2d point, Trajectory* traj,
                                                       double min_vel_trans)
{
}

void OscillationCostFunction::reset_oscillation_flags_if_possible(const point_2d& point,
                                                                  const point_2d& prev_point)
{
}

void OscillationCostFunction::reset_oscillation_flags()
{
}

bool OscillationCostFunction::set_oscillation_flags(Trajectory* traj, double min_vel_trans)
{
  return true;
}
}  // namespace navigator