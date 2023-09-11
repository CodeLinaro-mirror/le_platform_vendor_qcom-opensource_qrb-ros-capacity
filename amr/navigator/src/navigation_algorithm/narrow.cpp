/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include <vector>
#include <algorithm>
#include <opencv2/opencv.hpp>
#include <stdio.h>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "navigation_algorithm/astar.hpp"
#include "navigation_algorithm/nav_planner.hpp"
#include "marking_system/narrow_info.hpp"

namespace navigator
{


#define NARROW_COST (0)
#define MAX_NARROW (100)


bool  init_gridmap_narrow_area(uint8_t **grid_map,int map_height_size,int map_width_size,
const std::vector<narrow_info> narrow_list,float resolution)
{
  return true;
}

//函数判断path 是否经过 狭窄区域。
bool check_path_in_narrow_area(std::vector<float> &pathx,
      std::vector<float> &pathy, const std::vector<narrow_info> narrow_list)
{
  return true;
}


bool check_point_in_narrow_area(const narrow_area& area, point_2d& point)
{
  return false;
}

}