/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rvCostmapGeneratorImpl.h"

#include <fstream>

bool rvCostmapGeneratorImpl::initialize(const char* root_path)
{
  costmapWidthInWorld = 0.0f;
  costmapHeightInWorld = 0.0f;

  ObstacleLayer obsParam;
  InflationLayer inflationParam;
  float mapResolution;

  std::string configPath;
  configPath.append(root_path);
  std::ifstream cfg(configPath.c_str(), std::ifstream::in);
  if (cfg.is_open()) {
    printf("Successful to open configuration file: %s\n", configPath.c_str());

    std::string line;
    std::string itemName;
    while (std::getline(cfg, line)) {
      if (line.length() == 0) {
        continue;
      }
      if (line[0] == '#') {
        continue;
      }
      std::istringstream iss(line);
      itemName.clear();
      iss >> itemName;

      printf("%s\n", line.c_str());

      if (itemName.compare("integrationMethod:") == 0) {
        int i;
        iss >> i;  // obsParam.integrationMethod;
        // enum CombinationMethod {ADD, OVERWRITE, TRUEOVERWRITE, MAX};
        switch (i) {
          case 1:
            obsParam.integrationMethod = CombinationMethod::ADD;
            break;
          case 2:
            obsParam.integrationMethod = CombinationMethod::OVERWRITE;
            break;
          case 3:
            obsParam.integrationMethod = CombinationMethod::TRUEOVERWRITE;
            break;
          case 4:
            obsParam.integrationMethod = CombinationMethod::MAX;
            break;
          default:
            printf("No such integration method, will use MAX instead\n");
            obsParam.integrationMethod = CombinationMethod::TRUEOVERWRITE;
            break;
        }
        printf("integrationMethod: %d\n", i);
      } else if (itemName.compare("raytraceRange:") == 0) {
        iss >> obsParam.raytraceRange;
        printf("raytraceRange: %f\n", obsParam.raytraceRange);
      } else if (itemName.compare("marking:") == 0) {
        iss >> obsParam.marking;
        printf("marking: %d\n", obsParam.marking);
      } else if (itemName.compare("clearing:") == 0) {
        iss >> obsParam.clearing;
        printf("clearing: %d\n", obsParam.clearing);
      } else if (itemName.compare("costScalingFactor:") == 0) {
        iss >> inflationParam.costScalingFactor;
        printf("costScalingFactor: %f\n", inflationParam.costScalingFactor);
      } else if (itemName.compare("inflationRadius:") == 0) {
        iss >> inflationParam.inflationRadius;
        printf("inflationRadius: %f\n", inflationParam.inflationRadius);
      } else if (itemName.compare("inscribedRadius:") == 0) {
        iss >> inflationParam.inscribedRadius;
        printf("inscribedRadius: %f\n", inflationParam.inscribedRadius);
      } else if (itemName.compare("inflateUnknown:") == 0) {
        iss >> inflationParam.inflateUnknown;
        printf("inflateUnknown: %d\n", inflationParam.inflateUnknown);
      } else if (itemName.compare("mapResolution:") == 0) {
        iss >> mapResolution;
        printf("mapResolution: %f\n", mapResolution);
      } else if (itemName.compare("costmapHeightInWorld:") == 0) {
        iss >> costmapHeightInWorld;
        printf("costmapHeightInWorld: %f\n", costmapHeightInWorld);
      } else if (itemName.compare("costmapWidthInWorld:") == 0) {
        iss >> costmapWidthInWorld;
        printf("costmapWidthInWorld: %f\n", costmapWidthInWorld);
      }
    }
  } else {
    printf("Failed to load the AE configuration file in %s\n", configPath.c_str());
    return false;
  }

  /// TODO: is there any necessary to use the second parameter?
  objObstacle = new ObstacleMap(obsParam, obsParam.integrationMethod);
  objInflation = new InflationMap(inflationParam, mapResolution);

  if (objObstacle != NULL && objInflation != NULL) {
    printf("Successfully initilize the objects of obstacle and inflation!\n");
    return true;
  } else {
    printf(
        "Failed to do obstacle object or inflation object initialization and will return false!\n");
    return false;
  }
}

MapInfo rvCostmapGeneratorImpl::costmapGenerator(Pose2D& curRobotPose, MapInfo& gridMap,
                                                 std::vector<Pointcloud2D>& pointCloud)
{
  MapInfo tmp;

  // to see whether the robot pose is inside the map or not
  if (curRobotPose.postion[0] < gridMap.origin[0] || curRobotPose.postion[1] < gridMap.origin[1] ||
      curRobotPose.postion[0] > (gridMap.origin[0] + gridMap.mapWidth * gridMap.mapResolution) ||
      curRobotPose.postion[1] > (gridMap.origin[1] + gridMap.mapHeight * gridMap.mapResolution)) {
    printf(
        "Error: current robot pose is not inside the current static map, should be wrong somewhere "
        "and will return!\n");
    return tmp;
  }

  // update bounds for the final output map and get the map from static map
  this->updateBounds(curRobotPose, gridMap, tmp);
  //printf("after updateBOunds, %d, %d\n", tmp.mapWidth, tmp.mapHeight);

  // cv::imshow("staticCut", tmp.map);
  // cv::waitKey(2);

  // memset(&(tmp.map.data[0]),  NO_INFORMATION, sizeof(unsigned char) * tmp.mapHeight *
  // tmp.mapWidth);

  /*
    static int cnt = 0;
    cnt++;
    char cnts[5];
  */

  if (1) {
    // update bounds for costmap : building the obstacle layer and update the costmap ?
    cv::Mat obstacleMap;
    objObstacle->buildObstacleMap(pointCloud, tmp, obstacleMap);
    //printf("after buildObstacleMap, %d, %d\n", tmp.mapWidth, tmp.mapHeight);
    obstacleMap.copyTo(objObstacle->obstacleMap);
    /*
      sprintf(cnts, "%d", cnt);
      printf("%s\n", cnts);

      std::string str1 = "/home/robot/Desktop/work/girdMap";
      std::string str2 = "/home/robot/Desktop/work/obsMap";
      std::string str3 = "/home/robot/Desktop/work/tmp";

      str1.append(cnts);
      str2.append(cnts);
      str3.append(cnts);

      str1.append(".png");
      str2.append(".png");
      str3.append(".png");

      printf("%s\n", str1.c_str());
      printf("%s\n", str2.c_str());
      printf("%s\n", str3.c_str());

      cv::imwrite(str1.c_str(), gridMap.map);
      cv::imwrite(str2.c_str(), obstacleMap);
      cv::imwrite(str3.c_str(), tmp.map);
      //cv::waitKey();
    */

    // update costmap from obstacle map, this is error for simulation ,but it is ok for rb5
    objObstacle->updateCostFromObstacle(tmp,  obstacleMap);
	//printf("after updateCostFromObstacle, %d, %d\n", tmp.mapWidth, tmp.mapHeight);
    // cv::imshow("updateCostFromObstacle", tmp.map);
    // cv::waitKey(2);

    /*
      std::string str4 = "/home/robot/Desktop/work/merged";
      str4.append(cnts);
      str4.append(".png");
      cv::imwrite(str4.c_str(), tmp.map);
    */
  }
  // update cost using inflation
  objInflation->updateCostFromInflation(tmp);
  //printf("after updateCostFromInflation, %d, %d\n", tmp.mapWidth, tmp.mapHeight);
  // cv::imshow("updateCostFromInflation", tmp.map);
  // cv::waitKey(2);

  /*
    std::string str5 = "/home/robot/Desktop/work/inflation";
    str5.append(cnts);
    str5.append(".png");
    cv::imwrite(str5.c_str(), tmp.map);
  */

  return tmp;
}

void rvCostmapGeneratorImpl::deinitialize()
{
  if (objObstacle != NULL) {
    delete objObstacle;
    objObstacle = NULL;
  }

  if (objInflation != NULL) {
    delete objInflation;
    objInflation = NULL;
  }
}
