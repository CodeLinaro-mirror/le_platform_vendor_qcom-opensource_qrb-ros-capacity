/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/* astar algorithm test  */

#include <iostream>
#include <vector>
#include <algorithm>

#include "navigation_algorithm/astar.hpp"



//cost值大于200 的为障碍物，小于200的为free.
uint8_t grid_map[5][4] = {{150,3,4,5},
                {1,255,254,5},
                {1,201,202,5},
                {1,1,1,5},
                {1,1,1,5}};
uint16_t map_x = 5;
uint16_t map_y = 4;

uint16_t start[2] ={0,0};
uint16_t goal[2] ={4,3};
std::vector<uint16_t> path_x;
std::vector<uint16_t> path_y;

int main(int argc, char * argv[])
{
  return 0;
}


