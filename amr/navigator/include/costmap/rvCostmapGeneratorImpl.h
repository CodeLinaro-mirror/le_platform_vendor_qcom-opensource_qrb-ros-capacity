/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef COST_MAP_GENERATION_H_
#define COST_MAP_GENERATION_H_

#include "inflationMap.h"
#include "obstacleMap.h"
#include "rvCostmapGenerator.h"
#include "type.h"

struct rvCOSTMAP
{
  // read the parameters from the configuration file
  virtual bool initialize(const char* root_path) = 0;

  // get the costmap based on the input static map and laser scan
  // virtual bool determineGoal(const MapInfo map, const AEPOSE curPos, AEPOSE& goal, STATUS&
  // result) = 0;
  virtual MapInfo costmapGenerator(Pose2D& curRobotPose, MapInfo& gridMap,
                                   std::vector<Pointcloud2D>& pointCloud) = 0;

  // deconstruction the variables after finishing the tasks
  virtual void deinitialize() = 0;
};

class rvCostmapGeneratorImpl : public rvCOSTMAP
{
public:
  // read the parameters from the configuration file
  virtual bool initialize(const char* root_path);

  // get the costmap based on the input static map and laser scan
  // virtual bool determineGoal(const MapInfo map, const AEPOSE curPos, AEPOSE& goal, STATUS&
  // result) = 0;
  virtual MapInfo costmapGenerator(Pose2D& curRobotPose, MapInfo& gridMap,
                                   std::vector<Pointcloud2D>& pointCloud);

  // deconstruction the variables after finishing the tasks
  virtual void deinitialize();

protected:
  ObstacleMap* objObstacle;
  InflationMap* objInflation;
  float costmapHeightInWorld;
  float costmapWidthInWorld;

  inline void updateBounds(Pose2D& curRobotPose, MapInfo& gridMap, MapInfo& tmp)
  {
  }
};

#endif