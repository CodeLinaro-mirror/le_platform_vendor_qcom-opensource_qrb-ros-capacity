/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_COMMON
#define NAVIGATOR_COMMON

namespace navigator
{
// point in 2d map
typedef struct
{
  double x;      // x coordinate of point
  double y;      // y coordinate of point
  double angle;  // angle of point, unit: degree
} point_2d;

}  // namespace navigator

#endif