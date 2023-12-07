/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

//Function used to path planning

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>


#include "navigation_algorithm/astar.hpp"
#include "navigation_algorithm/nav_planner.hpp"


namespace navigator
{
NavPlanner::NavPlanner()
{
}

NavPlanner::~NavPlanner()
{
}

bool NavPlanner::world_to_map(double world_x, double world_y, uint16_t &map_x, uint16_t &map_y)
{
    return false;
}
void NavPlanner::map_to_world(uint16_t map_x, uint16_t map_y, double & world_x, double & world_y)
{
}
double NavPlanner::squared_distance()
{
    return 0;
}

void NavPlanner::init_plan_map(uint32_t map_x_size,uint32_t map_y_size)
{
}

void NavPlanner::update_global_map()
{
}

bool NavPlanner::make_pathplan(
                const point_2d & start,
                const point_2d & goal, double tolerance,
                std::vector<point_2d>  &path)
{
  return true;
}


void NavPlanner::parse_plan_from_grid(std::vector<uint16_t> path_height,
                    std::vector<uint16_t> path_weight, std::vector<point_2d> &path)
{
}

void NavPlanner::clear_plan_map_cell(uint16_t map_x, uint16_t map_y)
{
}

std::vector<point_2d> NavPlanner::create_plan(
                const point_2d & start,
                const point_2d & goal)
{
  std::vector<point_2d> res;
  return res;
}

bool NavPlanner::is_pose_outofdata(void)
{
    return false;
}

}


