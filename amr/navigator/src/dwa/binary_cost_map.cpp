/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "binary_cost_map.hpp"

namespace navigator
{
BinaryCostMap::BinaryCostMap() : width(0), height(0), resolution(0)
{
}

BinaryCostMap::~BinaryCostMap()
{
}

double BinaryCostMap::get_cell_cost(uint32_t x, uint32_t y)
{
  return 0;
}

uint32_t BinaryCostMap::get_cell_x_size()
{
  return width;
}

uint32_t BinaryCostMap::get_cell_y_size()
{
  return height;
}

bool BinaryCostMap::out_of_map(uint32_t px, uint32_t py)
{
  return false;
}

bool BinaryCostMap::get_cell_index(double px, double py, uint32_t& cell_x, uint32_t& cell_y)
{
  return false;
}

float BinaryCostMap::get_resolution()
{
  return resolution;
}

}  // namespace navigator
