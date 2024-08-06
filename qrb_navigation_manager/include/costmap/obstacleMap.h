/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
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

  void buildObstacleMap(std::vector<Pointcloud2D>& pointCloud, MapInfo& tmp, cv::Mat& outputMap);
  void updateCostFromObstacle(MapInfo& tmp, cv::Mat& obsMap);

  cv::Mat obstacleMap;

protected:
private:
  ObstacleLayer obstacleParam;
  CombinationMethod method;

  inline void bresenham2D(cv::Mat& at, unsigned int abs_da, unsigned int abs_db, int error_b,
                          int offset_a, int offset_b, unsigned int offset, unsigned int max_length)
  {
    unsigned int end = std::min(max_length, abs_da);
    for (unsigned int i = 0; i < end; ++i) {
      at.data[offset] = FREE_SPACE;
      offset += offset_a;
      error_b += abs_db;
      if ((unsigned int)error_b >= abs_da) {
        offset += offset_b;
        error_b -= abs_da;
      }
    }
    at.data[offset] = FREE_SPACE;
  }

  inline void raytraceLine(unsigned int& x0, unsigned int& y0, unsigned int& x1, unsigned int& y1,
                           const unsigned int& maxLength, cv::Mat& tmp)
  {
    // draw Bresenham's alogrithm for raytracing line and set the pixel in line with FREE value
    int dx = x1 - x0;
    int dy = y1 - y0;

    unsigned int abs_dx = abs(dx);
    unsigned int abs_dy = abs(dy);

    int offset_dx = sign(dx);
    int offset_dy = sign(dy) * tmp.cols;

    unsigned int offset = y0 * tmp.cols + x0;

    // we need to chose how much to scale our dominant dimension, based on the maximum length of the
    // line
    double dist = hypot(dx, dy);
    double scale = (dist == 0.0) ? 1.0 : std::min(1.0, maxLength / dist);

    // if x is dominant
    if (abs_dx >= abs_dy) {
      int error_y = abs_dx / 2;
      bresenham2D(tmp, abs_dx, abs_dy, error_y, offset_dx, offset_dy, offset,
                  (unsigned int)(scale * abs_dx));
    } else  // otherwise y is dominant
    {
      int error_x = abs_dy / 2;
      bresenham2D(tmp, abs_dy, abs_dx, error_x, offset_dy, offset_dx, offset,
                  (unsigned int)(scale * abs_dy));
    }
  }

  inline bool updateEndPoint(double& wx, double& wy, const double& ox, const double& oy,
                             unsigned int& x1, unsigned int& y1, MapInfo& tmp)
  {
    double originx = tmp.origin[0];
    double originy = tmp.origin[1];
    double mapendx = originx + tmp.mapWidth * tmp.mapResolution;
    double mapendy = originy + tmp.mapHeight * tmp.mapResolution;

    // now we also need to make sure that the enpoint we're raytracing
    // to isn't off the costmap and scale if necessary
    double a = wx - ox;
    double b = wy - oy;

    // the minimum value to raytrace from is the origin
    if (wx < originx) {
      // printf("wx will be modified because wx is less than originx %f %f\n", wx, originx);
      double t = (originx - ox) / a;
      wx = originx;
      wy = oy + b * t;
      // printf("wx wy is modified as %f %f\n", wx, wy);
    }
    if (wy < originy) {
      // printf("wy will be modified because wy is less than originy %f %f\n", wy, originy);
      double t = (originy - oy) / b;
      wx = ox + a * t;
      wy = originy;
      // printf("wx wy is modified as %f %f\n", wx, wy);
    }

    // the maximum value to raytrace to is the end of the map
    if (wx > mapendx) {
      // printf("wx will be modified because wx is larger than originx %f %f\n", wx, originx);
      double t = (mapendx - ox) / a;
      wx = mapendx - .001;
      wy = oy + b * t;
      // printf("wx wy is modified as %f %f\n", wx, wy);
    }
    if (wy > mapendy) {
      // printf("wy will be modified because wy is larger than originy %f %f\n", wy, originy);
      double t = (mapendy - oy) / b;
      wx = ox + a * t;
      wy = mapendy - .001;
      // printf("wx wy is modified as %f %f\n", wx, wy);
    }

    // now that the vector is scaled correctly... we'll get the map coordinates of its endpoint
    // check for legality just in case
    if (!world2map(wx, wy, x1, y1, tmp))
      return false;
    else
      return true;
  }

  inline void updateCostAddition(MapInfo& tmp, cv::Mat& obsMap)
  {
    if (obsMap.rows != tmp.map.rows || obsMap.cols != tmp.map.cols) {
      printf("Jiangtao: ERROR: Should be the same size. Will return");
      printf("obsMap size is %d %d and tmp map size is %d %d\n", obsMap.rows, obsMap.cols,
             tmp.map.rows, tmp.map.cols);
      return;
    }

    unsigned char* output = tmp.map.data;
    unsigned char* input = obsMap.data;

    for (int row = 0; row < obsMap.rows; row++) {
      unsigned int index = row * obsMap.cols;
      for (int col = 0; col < obsMap.cols; col++) {
        unsigned char obstacleValue = input[index + col];
        if (obstacleValue == NO_INFORMATION) {
          continue;
        }

        unsigned char oldmapValue = output[index + col];
        if (oldmapValue == NO_INFORMATION) {
          output[index + col] = obstacleValue;
        } else {
          int sum = oldmapValue + obstacleValue;
          if (sum >= INSCRIBED_INFLATED_OBSTACLE)
            output[index + col] = INSCRIBED_INFLATED_OBSTACLE - 1;
          else
            output[index + col] = sum;
        }
      }
    }
  }

  inline void updateCostTrueOverwrite(MapInfo& tmp, cv::Mat& obsMap)
  {
    if (obsMap.rows != tmp.map.rows || obsMap.cols != tmp.map.cols) {
      printf("ERROR: Should be the same size. Will return");
      return;
    }

    obsMap.copyTo(tmp.map);
  }

  inline void updateCostOverwrite(MapInfo& tmp, cv::Mat& obsMap)
  {
    if (obsMap.rows != tmp.map.rows || obsMap.cols != tmp.map.cols) {
      printf("ERROR: Should be the same size. Will return");
      return;
    }

    unsigned char* output = tmp.map.data;
    unsigned char* input = obsMap.data;

    for (int row = 0; row < obsMap.rows; row++) {
      unsigned int index = row * obsMap.cols;
      for (int col = 0; col < obsMap.cols; col++) {
        unsigned char obstacleValue = input[index + col];
        if (obstacleValue == NO_INFORMATION) {
          continue;
        }

        output[index + col] = obstacleValue;
      }
    }
  }

  inline void updateCostMax(MapInfo& tmp, cv::Mat& obsMap)
  {
    if (obsMap.rows != tmp.map.rows || obsMap.cols != tmp.map.cols) {
      printf("ERROR: Should be the same size. Will return");
      return;
    }

    unsigned char* output = tmp.map.data;
    unsigned char* input = obsMap.data;

    for (int row = 0; row < obsMap.rows; row++) {
      unsigned int index = row * obsMap.cols;
      for (int col = 0; col < obsMap.cols; col++) {
        unsigned char obstacleValue = input[index + col];
        if (obstacleValue == NO_INFORMATION) {
          continue;
        }

        unsigned char oldmapValue = output[index + col];
        if (oldmapValue == NO_INFORMATION || oldmapValue < obstacleValue) {
          output[index + col] = obstacleValue;
        }
      }
    }
  }
};

#endif