/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_CELL_HPP_
#define NAVIGATION_MANAGER_CELL_HPP_

#include <stdint.h>

namespace qrb
{
namespace navigation_manager
{

/**
 * @class navigation_manager::Cell
 * @desc Record the shortest path distance or goal distance used for scoring trajectories
 */
class Cell
{
public:
  /**
   * @desc A constructor for navigation_manager::Cell
   */
  explicit Cell();

  /**
   * @desc  Copy constructor
   * @param cell The Cell to be copied
   */
  Cell(const Cell& cell);

  /**
   * @desc A destructor for navigation_manager::Cell class
   */
  ~Cell();

  uint32_t cell_x;         // Cell index in the X direction of the grid map
  uint32_t cell_y;         // Cell index in the X direction of the grid map
  double target_distance;  // Distance from cell to target(path/goal)
  bool target_mark;        // Marked if computing path/goal distance
};
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_CELL_HPP_
