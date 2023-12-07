/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "dwa_planner.hpp"

#include "local_path_planner_limits.hpp"
#include "trajectory_scorer.hpp"

namespace navigator
{
DWAPlanner::DWAPlanner(DWAUtil* dwa_util)
  : dwa_util_(dwa_util)
  , obstacle_costs_(dwa_util)
  , path_costs_(dwa_util)
  , goal_costs_(dwa_util)
  , goal_front_costs_(dwa_util)
  , alignment_costs_(dwa_util)
{
}

DWAPlanner::DWAPlanner()
{
}

DWAPlanner::~DWAPlanner()
{
}

void DWAPlanner::update_plan_and_local_costs(point_2d current_point,
                                             std::vector<nav_2d_path_t>& global_path)
{

}

void DWAPlanner::update_plan_and_local_costs(point_2d current_point,
                                             std::vector<point_2d>& global_path)
{

}

void DWAPlanner::initialize(std::shared_ptr<BinaryCostMap> costmap)
{

}

Trajectory DWAPlanner::find_best_path(point_2d current_point)
{
  return best_trajectory_;
}

void DWAPlanner::set_twist(Trajectory& traj)
{

}

void DWAPlanner::get_local_plan_path(point_2d current_point, std::vector<point_2d>& global_path,
                                     std::shared_ptr<BinaryCostMap> local_cost_map,
                                     std::vector<point_2d>& local_path)
{
}

void DWAPlanner::prune_local_plan_path(point_2d current_point, std::vector<point_2d>& local_path)
{
}

void DWAPlanner::generate_global_path_sample(std::vector<nav_2d_path_t>& global_path,
                                             double sample_step, std::vector<point_2d>& sample)
{
}

void DWAPlanner::sample_line(nav_2d_path_t path, double sample_step, std::vector<point_2d>& sample)
{
}

// TODO:no direction
/*void DWAPlanner::sample_arc(nav_2d_path_t path, double sample_step, std::vector<point_2d>& sample)
{
}*/

bool DWAPlanner::out_of_local_window(local_window window, double px, double py)
{
  return true;
}

void DWAPlanner::print_binary_map()
{
}
}  // namespace navigator