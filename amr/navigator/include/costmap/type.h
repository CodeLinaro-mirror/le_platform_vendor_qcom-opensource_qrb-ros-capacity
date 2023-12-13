/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef TYPE_H_
#define TYPE_H_

#include <math.h>

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#define NO_INFORMATION 255
#define LETHAL_OBSTACLE 254
#define LETHAL_OBSTACLE_OPT 100
#define INSCRIBED_INFLATED_OBSTACLE 253
#define FREE_SPACE 0

enum CombinationMethod
{
  ADD,
  OVERWRITE,
  TRUEOVERWRITE,
  MAX
};

struct ObstacleLayer
{
  CombinationMethod integrationMethod;
  float raytraceRange;  // 3.0
  bool marking;         // true
  bool clearing;        // true
};

struct InflationLayer
{
  float costScalingFactor;  // 5.0
  float inflationRadius;    // 0.4
  float inscribedRadius;
  bool inflateUnknown;
};

struct Point2f
{
  Point2f(float x_, float y_)
  {
    x = x_;
    y = y_;
  }
  float x;
  float y;
};

struct Pose2D
{
  float postion[2];  // x, y
  float yaw;
};

struct Pointcloud2D
{
  Pointcloud2D()
  {
  }
  std::vector<Point2f> misses;   // x, y
  std::vector<Point2f> returns;  // x, y
  Pose2D origin;                 // sensor pose in the map
};

struct MapInfo
{
public:
  cv::Mat map;
  unsigned int mapWidth;
  unsigned int mapHeight;

  float mapResolution;
  float origin[2];
};

inline int sign(int x)
{
  return x > 0 ? 1.0 : -1.0;
}

inline bool world2map(double& wx, double& wy, unsigned int& mx, unsigned int& my, MapInfo& tmp)
{
  if (wx < tmp.origin[0] || wy < tmp.origin[1])
    return false;

  mx = (int)((wx - tmp.origin[0]) / tmp.mapResolution);
  my = (int)((wy - tmp.origin[1]) / tmp.mapResolution);

  if (mx < tmp.mapWidth && my < tmp.mapHeight)
    return true;

  return false;
}

inline void map2world(unsigned int& mx, unsigned int& my, double& wx, double& wy, MapInfo& tmp)
{
  wx = tmp.origin[0] + (mx + 0.5) * tmp.mapResolution;
  wy = tmp.origin[1] + (my + 0.5) * tmp.mapResolution;
}

#endif