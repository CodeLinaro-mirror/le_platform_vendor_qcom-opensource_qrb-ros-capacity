/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_CELL_HPP_
#define NAVIGATOR_CELL_HPP_

#include <stdint.h>

namespace navigator
{
/**
 * @class navigator::Cell
 * @desc Record the shortest path distance or goal distance used for scoring trajectories
 */
class Cell
{
public:
  /**
   * @desc A constructor for navigator::Cell
   */
  explicit Cell();

  /**
   * @desc  Copy constructor
   * @param cell The Cell to be copied
   */
  Cell(const Cell& cell);

  /**
   * @desc A destructor for navigator::Cell class
   */
  ~Cell();

  uint32_t cell_x;         // Cell index in the X direction of the grid map
  uint32_t cell_y;         // Cell index in the X direction of the grid map
  double target_distance;  // Distance from cell to target(path/goal)
  bool target_mark;        // Marked if computing path/goal distance
};
}  // namespace navigator
#endif  // NAVIGATOR_CELL_HPP_
