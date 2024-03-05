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
    if (costmapWidthInWorld < 0.05f || costmapHeightInWorld < 0.05f) {
      tmp.mapWidth = gridMap.mapWidth;
      tmp.mapHeight = gridMap.mapHeight;

      tmp.mapResolution = gridMap.mapResolution;
      tmp.origin[0] = gridMap.origin[0];
      tmp.origin[1] = gridMap.origin[1];

      // get the static map
      gridMap.map.copyTo(tmp.map);
    } else {
      tmp.mapWidth = costmapWidthInWorld / gridMap.mapResolution;
      tmp.mapHeight = costmapHeightInWorld / gridMap.mapResolution;

      tmp.mapResolution = gridMap.mapResolution;
      tmp.origin[0] = curRobotPose.postion[0] - (costmapWidthInWorld / 2);
      tmp.origin[1] = curRobotPose.postion[1] - (costmapHeightInWorld / 2);

      // get the static map
      bool upleftx = tmp.origin[0] > gridMap.origin[0];
      bool uplefty = tmp.origin[1] > gridMap.origin[1];
      bool botrightx = (tmp.origin[0] + costmapWidthInWorld) <
                       (gridMap.origin[0] + gridMap.mapWidth * gridMap.mapResolution);
      bool botrighty = (tmp.origin[1] + costmapHeightInWorld) <
                       (gridMap.origin[1] + gridMap.mapHeight * gridMap.mapResolution);
      if (upleftx && uplefty && botrightx && botrighty) {
        cv::Rect roi;
        roi.x = (tmp.origin[0] - gridMap.origin[0]) / gridMap.mapResolution;
        roi.y = (tmp.origin[1] - gridMap.origin[1]) / gridMap.mapResolution;
        roi.width = tmp.mapWidth;
        roi.height = tmp.mapHeight;

        gridMap.map(roi).copyTo(tmp.map);
      } else {
        MapInfo temp;
        temp.mapResolution = gridMap.mapResolution;
        temp.mapWidth = gridMap.mapWidth + tmp.mapWidth;
        temp.mapHeight = gridMap.mapHeight + tmp.mapHeight;
        temp.origin[0] = gridMap.origin[0] - costmapWidthInWorld / 2;
        temp.origin[1] = gridMap.origin[1] - costmapHeightInWorld / 2;

        temp.map = cv::Mat(temp.mapHeight, temp.mapWidth, CV_8UC1);

        memset(&(temp.map.data[0]), gridMap.map.data[0],
               sizeof(unsigned char) * temp.mapWidth * temp.mapHeight);
        cv::Rect roi;
        roi.x = tmp.mapWidth / 2;
        roi.y = tmp.mapHeight / 2;
        roi.width = gridMap.mapWidth;
        roi.height = gridMap.mapHeight;
        gridMap.map.copyTo(temp.map(roi));

        roi.x = (tmp.origin[0] - temp.origin[0]) / gridMap.mapResolution;
        roi.y = (tmp.origin[1] - temp.origin[1]) / gridMap.mapResolution;
        roi.width = tmp.mapWidth;
        roi.height = tmp.mapHeight;
        temp.map(roi).copyTo(tmp.map);
      }
    }
  }
};

#endif