/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "obstacleMap.h"
#define DEBUG

ObstacleMap::ObstacleMap(ObstacleLayer param, CombinationMethod m) {
  obstacleParam.clearing = param.clearing;
  obstacleParam.integrationMethod = param.integrationMethod;
  obstacleParam.marking = param.marking;
  obstacleParam.raytraceRange = param.raytraceRange;

  method = m;
}

void ObstacleMap::updateCostFromObstacle(MapInfo &tmp, cv::Mat &obsMap) {
  switch (method) {
  case ADD:
    updateCostAddition(tmp, obsMap);
    break;
  case TRUEOVERWRITE:
    updateCostOverwrite(tmp, obsMap);
    break;
  case OVERWRITE:
    updateCostOverwrite(tmp, obsMap);
    break;
  case MAX:
    updateCostMax(tmp, obsMap);
    break;
  default:
    printf("No such method for updateCostFromObstacle!\n");
    break;
  }
}

void ObstacleMap::buildObstacleMap(std::vector<Pointcloud2D> &pointCloud,
                                   MapInfo &tmp, cv::Mat &outputMap) {
  if (pointCloud.size() <= 0) {
    printf("Warning: there is not any pointcloud during buildObstacleMap and "
           "will return!\n");
    return;
  }

  // outputMap=cv::Mat(tmp.mapWidth, tmp.mapHeight, CV_8UC1);
  outputMap = cv::Mat(tmp.mapHeight, tmp.mapWidth, CV_8UC1);
  memset(outputMap.data, NO_INFORMATION, outputMap.rows * outputMap.cols);

#ifdef DEBUG1
  cv::imshow("beforeObstacle", outputMap);
  cv::waitKey(2);
#endif

  unsigned int maxLength =
      (unsigned int)(obstacleParam.raytraceRange / tmp.mapResolution);

  for (unsigned char i = 0; i < pointCloud.size(); i++) {
    unsigned int x0, y0;
    double ox = pointCloud[i].origin.postion[0];
    double oy = pointCloud[i].origin.postion[1];
    if (!world2map(ox, oy, x0, y0, tmp)) {
      printf("The origin of the sensor is outside the map and could not do the "
             "raytrace for it!, will "
             "try next one\n");
      continue;
    }

    // set the free area for the misses point cloud
    if (pointCloud[i].misses.size() > 0) {
      for (unsigned int cnt = 0; cnt < pointCloud[i].misses.size(); cnt++) {
        double wx = pointCloud[i].misses[cnt].x;
        double wy = pointCloud[i].misses[cnt].y;

        unsigned int x1, y1;
        if (!updateEndPoint(wx, wy, ox, oy, x1, y1, tmp))
          continue;

        raytraceLine(x0, y0, x1, y1, maxLength, outputMap);
      }
    }

    // set the free and obstacle area for the returns point cloud
    if (pointCloud[i].returns.size() > 0) {
      for (unsigned int cnt = 0; cnt < pointCloud[i].returns.size(); cnt++) {
        double wx = pointCloud[i].returns[cnt].x;
        double wy = pointCloud[i].returns[cnt].y;

        unsigned int x1, y1;
        if (!updateEndPoint(wx, wy, ox, oy, x1, y1, tmp))
          continue;

        raytraceLine(x0, y0, x1, y1, maxLength, outputMap);
      }

      // set the obstacle are for the returns points cloud
      for (unsigned int cnt = 0; cnt < pointCloud[i].returns.size(); cnt++) {
        double wx = pointCloud[i].returns[cnt].x;
        double wy = pointCloud[i].returns[cnt].y;

        unsigned int mx, my;
        if (!world2map(wx, wy, mx, my, tmp)) {
          // printf("Failed to compute the map coordinate for wx wy : %f %f\n",
          // wx, wy);
          continue;
        }

        outputMap.data[my * outputMap.cols + mx] = LETHAL_OBSTACLE;
      }
    }

#ifdef DEBUG1
    printf("pointCloud misses size is %d and return size is %d\n",
           pointCloud[i].misses.size(), pointCloud[i].returns.size());
    for (unsigned int cnt = 0; cnt < pointCloud[i].returns.size(); cnt++) {
      double wx = pointCloud[i].returns[cnt].x;
      double wy = pointCloud[i].returns[cnt].y;

      unsigned int mx, my;
      if (!world2map(wx, wy, mx, my, tmp)) {
        printf("Failed to compute the map coordinate for wx wy : %f %f\n", wx,
               wy);
        continue;
      }

      outputMap.data[my * obstacleMap.cols + mx] = 0;
    }

    // cv::circle(outputMap, cv::point(mx, my), 3);

#endif
  }

#ifdef DEBUG1
  cv::imshow("afterObstacle", outputMap);
  cv::waitKey(2);
#endif
}
