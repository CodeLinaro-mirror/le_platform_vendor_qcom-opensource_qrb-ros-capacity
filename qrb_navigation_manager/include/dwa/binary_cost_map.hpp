/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_BINARY_COST_MAP_HPP_
#define NAVIGATION_MANAGER_BINARY_COST_MAP_HPP_

#include <stdint.h>

#include <vector>
#include "rclcpp/rclcpp.hpp"


using namespace std;

namespace qrb
{
namespace navigation_manager
{

/**
 * @enum navigation_manager::CostMap
 * @desc Enum class describes the cost of cell in map.
 */
enum class CostMap
{
  FREE = 0,      // this gird is free in cost map
  OBSTACLE = 1,  // this gird is obstacle in cost map
  UNKNOWN = 2,   // this gird is unkown in cost map
};

/**
 * @class navigation_manager::BinaryCostMap
 * @desc Binary Cost Map
 * data
 */
class BinaryCostMap
{
public:
  /**
   * @desc A constructor for navigation_manager::BinaryCostMap
   */
  explicit BinaryCostMap();

  /**
   * @desc A destructor for navigation_manager::BinaryCostMap class
   */
  ~BinaryCostMap();

  /**
   * @desc Get the cost of cell
   * @param x The x index of cell
   * @param x The y index of cell
   */
  double get_cell_cost(uint32_t x, uint32_t y);

  /**
   * @desc Get the size of cell in x direction
   */
  uint32_t get_cell_x_size();

  /**
   * @desc Get the size of cell in y direction
   */
  uint32_t get_cell_y_size();

  /**
   * @desc Confirm if the point is outside the map
   */
  bool out_of_map(uint32_t px, uint32_t py);

  /**
   * @desc Get the cell index of point
   */
  bool get_cell_index(double px, double py, uint32_t& cell_x, uint32_t& cell_y);

  /**
   * @desc Get the resolution of map
   */
  float get_resolution();

  float resolution = 0;           // the map resolution, it is the side length of cell, uint:m/cell
  uint32_t width = 0;             // Map width, it is also the nubmer of cell in x direction
  uint32_t height = 0;            // Map height, it is also the nubmer of cell in y direction
  std::vector<uint8_t> data;  // data is 1 or 0, 1 means obstacle, 0 means free
  double origin_x;
  double origin_y;

private:
  rclcpp::Logger logger_{ rclcpp::get_logger("binary_cost_map") };
};
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_BINARY_COST_MAP_HPP_
