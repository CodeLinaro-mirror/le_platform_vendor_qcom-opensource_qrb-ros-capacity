/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "cell.hpp"

#include <cfloat>

namespace navigator
{
Cell::Cell() : cell_x(0), cell_y(0), target_distance(DBL_MAX), target_mark(false)
{
}

Cell::Cell(const Cell& cell)
  : cell_x(cell.cell_x)
  , cell_y(cell.cell_y)
  , target_distance(cell.target_distance)
  , target_mark(cell.target_mark)
{
}

Cell::~Cell()
{
}
}  // namespace navigator