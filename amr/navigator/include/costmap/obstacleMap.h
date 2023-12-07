/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef OBSTACLE_H_
#define OBSTACLE_H_

#include "type.h"

class ObstacleMap
{
public:
  ObstacleMap(ObstacleLayer param, CombinationMethod m);
  ~ObstacleMap()
  {
  }

  void buildObstacleMap(std::vector<Pointcloud2D>& pointCloud, MapInfo& tmp);
  void updateCostFromObstacle(MapInfo& tmp);


protected:
private:
  ObstacleLayer obstacleParam;
  CombinationMethod method;

};

#endif