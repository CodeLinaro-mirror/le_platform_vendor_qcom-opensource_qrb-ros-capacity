/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "grid_map.hpp"


namespace navigator
{
GridMap::GridMap() : size_x_(0), size_y_(0)
{
}

GridMap::GridMap(uint32_t size_x, uint32_t size_y) : size_x_(size_x), size_y_(size_y)
{
}

GridMap::GridMap(const GridMap& map)
{
}

GridMap::~GridMap()
{
}

void GridMap::init_grid_map()
{

}

uint32_t GridMap::get_index(uint32_t x, uint32_t y)
{
  return size_x_ * y + x;
}

GridMap& GridMap::operator=(const GridMap& map)
{
  return *this;
}

void GridMap::check_size(uint32_t size_x, uint32_t size_y)
{
}

bool GridMap::update_path_cell(Cell* current_cell, Cell* check_cell, std::shared_ptr<BinaryCostMap>& costmap)
{

  return true;
}

// reset the path or goal distance fields for all cells
void GridMap::reset_path_distance()
{
}

void GridMap::adjust_plan_resolution(const std::vector<point_2d>& global_plan_in,
                                     std::vector<point_2d>& global_plan_out, double resolution)
{
}

void GridMap::set_target_cells(std::shared_ptr<BinaryCostMap>& costmap, std::vector<point_2d>& global_path)
{
}

void GridMap::set_local_goal(std::shared_ptr<BinaryCostMap>& costmap, std::vector<point_2d>& global_path)
{
}

void GridMap::compute_target_distance(queue<Cell*>& distance_queue, std::shared_ptr<BinaryCostMap>& costmap)
{
}

void GridMap::print_target_distance(queue<Cell*>& distance_queue)
{
}

void GridMap::print_binary_map(std::shared_ptr<BinaryCostMap>& costmap)
{
}

void GridMap::print_global_path(std::vector<point_2d>& global_path)
{
}

}  // namespace navigator