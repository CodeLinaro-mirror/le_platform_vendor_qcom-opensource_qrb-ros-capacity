/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NARROW_INFO_HPP_
#define NARROW_INFO_HPP_

#include <cstdint>
#include <memory>

#include "common/common.hpp"

namespace qrb
{
namespace navigation_manager
{

struct narrow_area
{
  double point1_x;
  double point1_y;
  double point2_x;
  double point2_y;
  double point3_x;
  double point3_y;
  double point4_x;
  double point4_y;
};

struct narrow_info
{
  uint8_t id;
  narrow_area area;
  std::shared_ptr<point_2d> marked_point1;
  std::shared_ptr<point_2d> marked_point2;
};
}  // namespace navigation_manager
}  // namespace qrb

#endif  // NARROW_INFO_HPP_