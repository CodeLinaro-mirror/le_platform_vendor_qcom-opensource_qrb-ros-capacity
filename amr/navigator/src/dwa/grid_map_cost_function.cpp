/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "grid_map_cost_function.hpp"


namespace navigator
{
GridMapCostFunction::GridMapCostFunction(DWAUtil* dwautil, double xshift)
  : dwa_util(dwautil)
  , grid_map(dwautil->get_cost_map()->get_cell_x_size(), dwautil->get_cost_map()->get_cell_y_size())
  , xshift_(xshift)
  , aggregation_type(Last)
{
}

GridMapCostFunction::GridMapCostFunction()
{
}

GridMapCostFunction::~GridMapCostFunction()
{
}

void GridMapCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}

double GridMapCostFunction::get_cell_cost(uint32_t cx, uint32_t cy)
{
  return 0;
}

void GridMapCostFunction::set_x_shift(double xshift)
{
  xshift_ = xshift;
}

double GridMapCostFunction::obstacle_cost()
{
  return grid_map.obstacle_cost();
}

double GridMapCostFunction::invalid_cell_cost()
{
  return grid_map.invalid_cell_cost();
}

double GridMapCostFunction::score_trajectory(Trajectory& traj)
{
  double cost = 0.0;
  return cost;
}
}  // namespace navigator