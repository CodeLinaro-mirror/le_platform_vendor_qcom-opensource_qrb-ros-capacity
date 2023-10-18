/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_scorer.hpp"

namespace navigator
{
TrajectoryScorer::TrajectoryScorer()
{
}

TrajectoryScorer::TrajectoryScorer(
               TrajectoryGenerator* generator,
               std::vector<TrajectoryCostFunction*>& scorers,
               DWAUtil* dwa_util)
{
}

TrajectoryScorer::~TrajectoryScorer()
{
}

bool TrajectoryScorer::find_best_trajectory(
                          Trajectory& traj,
                          vector<Trajectory>* all_explored)
{
  return true;
}

double TrajectoryScorer::score_trajectory(Trajectory& traj, double& best_traj_cost)
{
  double trajectory_cost = 0;
  return trajectory_cost;
}

void TrajectoryScorer::get_best_trajectory(
                          Trajectory& traj,
                          vector<Trajectory>& best_trajs)
{
}

std::string TrajectoryScorer::function_id_to_string(uint8_t id)
{
  return "invalid cost function";
}

void TrajectoryScorer::print_best_trajectory(Trajectory& traj)
{
}

void TrajectoryScorer::print_binary_map()
{
}
}  // namespace navigator