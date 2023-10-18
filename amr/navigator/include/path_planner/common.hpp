/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_COMMON
#define NAVIGATOR_COMMON

namespace navigator
{
class point_2d
{
public:
  double point_x;
  double point_y;
  double point_angle;
};

// point in 2d map
typedef struct
{
  double point_x;      // x coordinate of point
  double point_y;      // y coordinate of point
  double point_angle;  // angle of point, unit: degree
} point_2d_t;
}  // namespace navigator

#endif