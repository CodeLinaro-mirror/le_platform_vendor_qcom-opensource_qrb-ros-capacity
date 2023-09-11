/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_COST_MAP_2D_ROS_H_
#define NAVIGATOR_COST_MAP_2D_ROS_H_

#include <time.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <mutex>

#include <string>
#include <vector>


#include "rvCostmapGenerator.h"

#define DEBUG_VIEWER
#define DEBUG_LOGGING

class CostMap2DROS
{
  struct ObstacleData
  {
    time_t time;
  };


public:
  CostMap2DROS(std::string confPath, std::string name)
  {
  }

  ~CostMap2DROS()
  {
  }

  bool initParameter(std::string path);
  rvCOSTMAP* rvCostMapObj;

private:
  float costmapGenerationFrequency;
  float costmapFrequency;
  std::string costmapTopicName;

  ///////////////////////// from configuration ////////////////////////////////

  // cost map generation frequecy
  int timeDuration1;
  int timeDuration2;
  int costmapPublishFreq;

  // obstacle layer
  ObstacleLayer obstacleParam;

  // integration map method <static map + obstcale map>
  std::mutex costMapMutex;

  /////////////////////// save the data from call back functions ///////////////
  std::vector<ObstacleData> obstacleData;
  StaticData staticData;

  std::mutex obstacleDataMutex;
  std::mutex staticDataMutex;
  /// only static map is recevied, laser scan can be subscribed. This is because the number of laser
  /// scan could be too larger before static map subscribed if the SLAM started later. all of the
  /// laser scan before the map recevied is useless. we need both of the laser scan and static map
  /// to do cost map generation. The sencond factor is that we hope use it to avoud "dead-lock"
  bool isStaticMapReceived;

  // need to do initialization for this variable, which will be utilized during transfromation from
  // laser data to point cloud
  bool isLaserAngleInitialized;
  // std::vector<float> laserAngles;
  std::vector<float> cosLaserAngles;
  std::vector<float> sinLaserAngles;

  void costmapPublisher();
  bool trasformLaser2Pointcloud(const std::vector<ObstacleData>& laserDataVector,
                                std::vector<Pointcloud2D>& pointCloud);
  bool transform2MapInfo(StaticData& staticData, MapInfo& gridMap);
  void costmapGenerationCallback();

  // conversion map table from unsigned char to int8_t
  void conversionTableGeneration();
  char costmapConversionTable[256];
  uint64_t print_count_;
};
#endif  // NAVIGATOR_COST_MAP_2D_ROS_H_

