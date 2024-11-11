/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "binary_cost_map.hpp"

namespace qrb {
namespace navigation_manager {

BinaryCostMap::BinaryCostMap() : width(0), height(0), resolution(0) {}

BinaryCostMap::~BinaryCostMap() {}

double BinaryCostMap::get_cell_cost(uint32_t x, uint32_t y) {
  uint32_t index = y * width + x;
  double cost = data[index];
  if (cost == (double)CostMap::OBSTACLE) {
    RCLCPP_DEBUG(logger_, "Cell (%u, %u) is obstacle on binary cost map ", x,
                 y);
  } else if (cost == (double)CostMap::UNKNOWN) {
    RCLCPP_DEBUG(logger_, "Cell (%u, %u) is unknown on binary cost map ", x, y);
  }
  return cost;
}

uint32_t BinaryCostMap::get_cell_x_size() { return width; }

uint32_t BinaryCostMap::get_cell_y_size() { return height; }

bool BinaryCostMap::out_of_map(uint32_t px, uint32_t py) {
  px = 0;
  py = 0;
  return false;
}

bool BinaryCostMap::get_cell_index(double px, double py, uint32_t &cell_x,
                                   uint32_t &cell_y) {
  /*if ((px < origin_x) || (py < origin_y)) {
    return false;
  }

  cell_x = (uint32_t)((px - origin_x) / resolution);
  cell_y = (uint32_t)((py - origin_y) / resolution);*/

  if ((px < 0) || (py < 0)) {
    return false;
  }

  cell_x = (uint32_t)(px / resolution);
  cell_y = (uint32_t)(py / resolution);

  if ((cell_x < width) && (cell_y < height)) {
    return true;
  }
  return false;
}

float BinaryCostMap::get_resolution() { return resolution; }

} // namespace navigation_manager
} // namespace qrb
