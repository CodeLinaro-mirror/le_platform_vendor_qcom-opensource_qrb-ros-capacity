/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include <vector>
#include <algorithm>

#include "navigation_algorithm/astar.hpp"

namespace navigator
{
bool node_cmp(navigator::Astar::AstarNode *node1,navigator::Astar::AstarNode *node2)
{
  return true;
}

Astar::Astar(void)
{
}
Astar::~Astar(void)
{
}

void Astar::init_gridmap(uint8_t **  map,uint16_t map_x,uint16_t map_y)
{
}

void Astar::init_sign(uint16_t map_x, uint16_t map_y)
{
}


void Astar::set_gridmap(uint8_t **  map,uint16_t map_x,uint16_t map_y)
{
}
void Astar::set_map_start_goal_vertex(uint16_t *start,uint16_t *goal)
{
}

uint8_t Astar::get_next_node_index(uint16_t center_x,uint16_t center_y,uint16_t *x_axis, uint16_t *y_axis)
{
  return 0;
}

void Astar::set_astar_arr(void)
{
}

float Astar::get_node_g_cost(uint16_t *node_1_axis,uint16_t *node_2_axis)
{
  float g_cost = 1.0;
  return  g_cost;
}

bool Astar::get_astar_path(std::vector<uint16_t> &path_x, std::vector<uint16_t> &path_y)
{
  return 0;
}

int Astar::calculate_path_from_node(Astar::AstarNode * node, std::vector<uint16_t> &path_x, std::vector<uint16_t> &path_y)
{
  uint16_t len = 0;
  return len;
}
}
