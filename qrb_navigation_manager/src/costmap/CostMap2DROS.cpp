/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "CostMap2DROS.h"

void CostMap2DROS::conversionTableGeneration() {
  costmapConversionTable[0] = 0;     // free
  costmapConversionTable[253] = 99;  // inscribed obstacle
  costmapConversionTable[254] = 100; // lethal obstacle
  costmapConversionTable[255] = -1;  // unknown

  for (int i = 1; i <= 252; i++) {
    costmapConversionTable[i] = char(1 + (97 * (i - 1) / 251));
  }
}

bool CostMap2DROS::initParameter(std::string path) {
  std::ifstream cfg(path.c_str(), std::ifstream::in);
  if (cfg.is_open()) {
    printf("Successful to open configuration file: %s\n", path.c_str());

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
      if (itemName.compare("raytraceRange:") == 0) {
        iss >> obstacleParam.raytraceRange;
        printf("raytraceRange: %f\n", obstacleParam.raytraceRange);
      } else if (itemName.compare("costmapGenerationFrequency:") == 0) {
        int freq;
        iss >> freq;
        // timeDuration1 = 1.0 / freq * 1000;
        timeDuration1 = 100;
        printf("timeDuration1: %d\n", timeDuration1);
      } else if (itemName.compare("costmapPublishrequency:") == 0) {
        iss >> costmapPublishFreq;
        timeDuration2 = 1.0 / costmapPublishFreq * 1000;
        printf("timeDuration2: %d\n", timeDuration2);
        printf("costmapPublishFreq: %d\n", costmapPublishFreq);
      } else if (itemName.compare("costmapTopicName:") == 0) {
        iss >> costmapTopicName;
        printf("costmapTopicName: %s\n", costmapTopicName.c_str());
      }
    }
  } else {
    printf("Failed to load the costmap configuration file in %s\n",
           path.c_str());
    return false;
  }

  return true;
}

nav_msgs::msg::OccupancyGrid CostMap2DROS::getCostmap() {
  nav_msgs::msg::OccupancyGrid curcostMap;
  costMapMutex.lock();
  // curcostMap = costMap;

  curcostMap.info.resolution = costMap.info.resolution;
  curcostMap.info.origin.position.x = costMap.info.origin.position.x;
  curcostMap.info.origin.position.y = costMap.info.origin.position.y;
  curcostMap.info.origin.position.z = costMap.info.origin.position.z;
  curcostMap.info.origin.orientation.w = costMap.info.origin.orientation.w;
  curcostMap.info.width = costMap.info.width;
  curcostMap.info.height = costMap.info.height;
  uint32_t len = costMap.info.height * costMap.info.width;
  curcostMap.data.resize(len);
  for (uint32_t i = 0; i < len; i++) {
    curcostMap.data[i] = costMap.data[i];
  }
  curcostMap.header.stamp = costMap.header.stamp;
  curcostMap.header.frame_id = costMap.header.frame_id;
  costMapMutex.unlock();

  RCLCPP_DEBUG(
      this->get_logger(), "getCostmap,r=%.2f, w=%d, h=%d, origin(%f,%f)",
      curcostMap.info.resolution, curcostMap.info.width, curcostMap.info.height,
      curcostMap.info.origin.position.x, curcostMap.info.origin.position.y);

  return curcostMap;
}

void CostMap2DROS::costmapPublisher() {
  costMapMutex.lock();
  costmapPub->publish(costMap);
  costMapMutex.unlock();

  if (static_) {
    RCLCPP_DEBUG(this->get_logger(), "pusblish global static costmap");
  }
}

bool CostMap2DROS::trasformLaser2Pointcloud(
    const std::vector<ObstacleData> &laserDataVector,
    std::vector<Pointcloud2D> &pointCloud) {
  if (laserDataVector.size() == 0) {
    RCLCPP_DEBUG(this->get_logger(),
                 "no laser datga in the input vector and will return");
    return false;
  } else {
    if (print_laser_count_ % 300 == 0) {
      RCLCPP_INFO(this->get_logger(),
                  "trasformLaser2Pointcloud, laser size=%ld",
                  laserDataVector.size());
    }
  }

  for (unsigned char cnt = 0; cnt < laserDataVector.size(); cnt++) {
    const ObstacleData *curData = &laserDataVector[cnt];

    Pointcloud2D curPointcloud2D;

    curPointcloud2D.origin.postion[0] =
        curData->sensorPoseInWorld.transform.translation.x;
    curPointcloud2D.origin.postion[1] =
        curData->sensorPoseInWorld.transform.translation.y;

    double qx = curData->sensorPoseInWorld.transform.rotation.x;
    double qy = curData->sensorPoseInWorld.transform.rotation.y;
    double qz = curData->sensorPoseInWorld.transform.rotation.z;
    double qw = curData->sensorPoseInWorld.transform.rotation.w;
    double siny = 2 * (qw * qz + qx * qy);
    double cosy = 1 - 2 * (qy * qy + qz * qz);
    curPointcloud2D.origin.yaw =
        std::atan2(siny, cosy); // TODO: check in x-y plan whether the yaw
                                // equals to W of si yuan shu

    float cosv = cos(curPointcloud2D.origin.yaw);
    float sinv = sin(curPointcloud2D.origin.yaw);
    for (unsigned int i = 0; i < (*curData).data.ranges.size(); i++) {
      // check the effectiveness and classfy the valid measurements as misses
      // and returns
      auto range = (double)(*curData).data.ranges[i];
      if (/*range == NULL || */ (range < -30 ||
                                 range > 30)) // TODO: to check whether it's
                                              // correct or not
        continue;

      // filter points hit on robot
      // scan scope is 200 degree
      if ((i > LASER_SCAN_MIN_ANGLE) && (i < LASER_SCAN_MAX_ANGLE)) {
        continue;
      }

      // point in laser coordinate
      float lx = range * cosLaserAngles[i];
      float ly = range * sinLaserAngles[i];

      // point in map coordinate
      float lxx = lx * cosv - ly * sinv + curPointcloud2D.origin.postion[0];
      float lyy = lx * sinv + ly * cosv + curPointcloud2D.origin.postion[1];

      if (range < obstacleParam.raytraceRange) {
        curPointcloud2D.returns.push_back(Point2f(lxx, lyy));
      } else {
        curPointcloud2D.misses.push_back(Point2f(lxx, lyy));
      }
    }

    pointCloud.push_back(curPointcloud2D);
  }

  return true;
}

bool CostMap2DROS::transform2MapInfo(StaticData &staticData,
                                     MapInfo &gridMap) //, cv::Mat &gridMap)
{
  if (staticData.staticMap.info.width <= 0 ||
      staticData.staticMap.info.height <= 0) {
    RCLCPP_INFO(this->get_logger(), "invalid static map and will return");
    return false;
  }

  gridMap.mapHeight = staticData.staticMap.info.height;
  gridMap.mapWidth = staticData.staticMap.info.width;
  gridMap.mapResolution = staticData.staticMap.info.resolution;
  gridMap.origin[0] = staticData.staticMap.info.origin.position.x;
  gridMap.origin[1] = staticData.staticMap.info.origin.position.y;

  cv::Mat tmp(gridMap.mapHeight, gridMap.mapWidth, CV_8UC1);
  memcpy(tmp.data, &(staticData.staticMap.data[0]),
         sizeof(unsigned char) * gridMap.mapHeight * gridMap.mapWidth);
  tmp.copyTo(gridMap.map);

#ifdef DEBUG_LOGGING1
  printf("transform2MapInfo: mapHeight is %d\n", gridMap.mapHeight);
  printf("transform2MapInfo: mapWidth is %d\n", gridMap.mapWidth);
  printf("transform2MapInfo: map origin is %f %f\n", gridMap.origin[0],
         gridMap.origin[1]);
#endif

#ifdef DEBUG_VIEWER1
  cv::imshow("raw static map", gridMap.map);
  cv::waitKey(2);
#endif

  return true;
}

void CostMap2DROS::costmapGenerationCallback() {
  // return if there is no static map recevied to avoid dead-lock
  if (!isStaticMapReceived) {
    RCLCPP_INFO(this->get_logger(),
                "no static map recevied, wait for static map");
    return;
  }

  RCLCPP_DEBUG(this->get_logger(),
               "in the beginning of costmapGenertionCallback");

  // get the relative data including ObstacleData and StaticData, clear the
  // existing data if necessary
  std::vector<ObstacleData> tmpObstacleData;
  StaticData tmpStaticData;
  staticDataMutex.lock();
  tmpStaticData.staticMap = staticData.staticMap;
  staticDataMutex.unlock();

  RCLCPP_DEBUG(this->get_logger(),
               "finish copy the static map data, size = %ld",
               obstacleData.size());

  obstacleDataMutex.lock();
  time_t curTime((time_t)NULL);
  while (obstacleData.size()) {
    ObstacleData storedData = obstacleData.back();
    obstacleData.pop_back();

    // if ((curTime - storedData.time) < (1.0 / costmapGenerationFrequency) *
    //                                       1e6)  // TODO: check if the timer
    //                                       unit is correct or not
    uint32_t t1 = (curTime - storedData.time) * 1000;
    uint32_t t2 = 100;
    RCLCPP_DEBUG(this->get_logger(),
                 "t1= %d, t2 = %d, costmapGenerationFrequency=%f", t1, t2,
                 costmapGenerationFrequency);
    if (t1 < t2) {
      tmpObstacleData.push_back(storedData);
      RCLCPP_DEBUG(this->get_logger(), "======PUSH back laser data");
    } else {
      obstacleData.clear();
    }
  }
  obstacleDataMutex.unlock();

  RCLCPP_DEBUG(this->get_logger(), "finish copy the laser scan data");
  if ((tmpObstacleData.size() != 0) && (print_laser_count_ % 300 == 0)) {
    RCLCPP_INFO(this->get_logger(), "there are %ld laser scan",
                tmpObstacleData.size());
  }

  // preprocessing the static map to image in opencv
  MapInfo gridMap;
  if (!transform2MapInfo(tmpStaticData, gridMap)) //, gridMap))
  {
    RCLCPP_DEBUG(this->get_logger(),
                 "will return from costmapGenerationCallback due to failure of "
                 "transform2MapInfo");
    return;
  }

#ifdef DEBUG_VIEWER1
  cv::imshow("rawMap", gridMap.map);
  cv::waitKey(2);

  cv::imwrite("/home/robot/Desktop/work/rawmap.png", gridMap.map);

  while (1) {
  };
#endif

  // preprocessing the data including ray range, data format and coordination
  // transformation
  std::vector<Pointcloud2D> pointCloud;
  if (!static_ && !trasformLaser2Pointcloud(tmpObstacleData, pointCloud)) {
    RCLCPP_DEBUG(this->get_logger(),
                 "will return from costmapGenerationCallback due to failure of "
                 "transformLaser2PointCloud");
    return;
  } else {
#ifdef DEBUG_VIEWER111

    cv::Mat colorMat(gridMap.mapWidth, gridMap.mapHeight, CV_8UC3);
    memset(colorMat.data, 255, 3 * colorMat.rows * colorMat.cols);

    for (unsigned char i = 0; i < pointCloud.size(); i++) {
      unsigned int x0, y0;
      double ox = pointCloud[i].origin.postion[0];
      double oy = pointCloud[i].origin.postion[1];
      if (!world2map(ox, oy, x0, y0, gridMap)) {
        printf("The origin of the sensor is outside the map and could not do "
               "the raytrace for it!, "
               "will try next one\n");
        continue;
      }

      printf("pointCloud misses size is %d and return size is %d\n",
             pointCloud[i].misses.size(), pointCloud[i].returns.size());
      for (unsigned int cnt = 0; cnt < pointCloud[i].returns.size(); cnt++) {
        double wx = pointCloud[i].returns[cnt].x;
        double wy = pointCloud[i].returns[cnt].y;

        unsigned int mx, my;
        if (!world2map(wx, wy, mx, my, gridMap)) {
          printf("Failed to compute the map coordinate for wx wy : %f %f\n", wx,
                 wy);
          continue;
        }

        // outputMap.data[my * obstacleMap.rows + mx] = 0;
        colorMat.data[my * colorMat.rows * 3 + 3 * mx + 0] = 255;
        colorMat.data[my * colorMat.rows * 3 + 3 * mx + 1] = 0;
        colorMat.data[my * colorMat.rows * 3 + 3 * mx + 2] = 0;
      }

      cv::circle(colorMat, cv::Point(x0, y0), 3, cv::Scalar(20));

      cv::imshow("colorMat", colorMat);
      cv::waitKey(10);
    }
#endif
  }

  // get the current robot pose in map
  Pose2D curRobotPose;
  geometry_msgs::msg::TransformStamped transformStamped;
  try {
    transformStamped = tfBuffer->lookupTransform(
        "map", "base_link", tf2::TimePoint(), tf2::durationFromSec(1.0));
  } catch (tf2::LookupException &ex) {
    RCLCPP_INFO(this->get_logger(),
                "transform from base_link to map not ready");
    return;
  }
  curRobotPose.postion[0] = transformStamped.transform.translation.x;
  curRobotPose.postion[1] = transformStamped.transform.translation.y;

  double qx = transformStamped.transform.rotation.x;
  double qy = transformStamped.transform.rotation.y;
  double qz = transformStamped.transform.rotation.z;
  double qw = transformStamped.transform.rotation.w;
  double siny = 2 * (qw * qz + qx * qy);
  double cosy = 1 - 2 * (qy * qy + qz * qz);
  curRobotPose.yaw =
      std::atan2(siny, cosy); // TODO: check in x-y plan whether the yaw equals
                              // to W of si yuan shu

  curRobotPose.yaw = transformStamped.transform.rotation.w;

  // generate the costmap where these code should be protected by located in our
  // SDK
  MapInfo outputCostMap =
      rvCOSTMAP_Generator(rvCostMapObj, curRobotPose, gridMap, pointCloud);

  // update the costmap
  costMapMutex.lock();
  costMap.info.resolution = outputCostMap.mapResolution;
  costMap.info.origin.position.x = outputCostMap.origin[0];
  costMap.info.origin.position.y = outputCostMap.origin[1];
  costMap.info.origin.position.z = 0;
  costMap.info.origin.orientation.w = 1.0;
  costMap.info.width = outputCostMap.mapWidth;
  costMap.info.height = outputCostMap.mapHeight;

  // printf("costmap width and height are: %d %d\n", costMap.info.width,
  // costMap.info.height);
  RCLCPP_DEBUG(this->get_logger(), "before resize data to final buffer");
  costMap.data.resize(costMap.info.height * costMap.info.width);
  RCLCPP_DEBUG(this->get_logger(), "before copying data to final buffer");
  // memcpy((void *)(costMap.data[0]), outputCostMap.map.data, sizeof(unsigned
  // char) * outputCostMap.mapHeight * outputCostMap.mapWidth);
  unsigned int idx = 0;
  for (unsigned int y = 0; y < costMap.info.height; y++) {
    for (unsigned int x = 0; x < costMap.info.width; x++) {
      unsigned int index = costMap.info.width * y + x;
      costMap.data[idx++] =
          costmapConversionTable[outputCostMap.map.data[index]];
    }
  }

  costMap.header.stamp = get_clock()->now();
  costMap.header.frame_id = "/map";

  costMapMutex.unlock();
  RCLCPP_DEBUG(this->get_logger(), "after copying data to final buffer");
}

void CostMap2DROS::mapCallback(
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {
  // determine the robot pose in map through tf
  geometry_msgs::msg::TransformStamped transformStamped;

  try {
    transformStamped = tfBuffer->lookupTransform(
        "map", "base_link", tf2::TimePoint(), tf2::durationFromSec(1.0));
  } catch (tf2::LookupException &ex) {
    RCLCPP_INFO(this->get_logger(),
                "transform from base_link to map not ready");
    return;
  }

  if (print_map_count_ % 60 == 0) {
    RCLCPP_INFO(this->get_logger(), "receive a map");
  }
  print_map_count_++;

  staticDataMutex.lock();

  staticData.staticMap.info.resolution = map->info.resolution;
  staticData.staticMap.info.origin.position.x = map->info.origin.position.x;
  staticData.staticMap.info.origin.position.y = map->info.origin.position.y;
  staticData.staticMap.info.origin.position.z = map->info.origin.position.z;
  staticData.staticMap.info.origin.orientation.w =
      map->info.origin.orientation.w;
  staticData.staticMap.info.width = map->info.width;
  staticData.staticMap.info.height = map->info.height;
  uint32_t len =
      staticData.staticMap.info.height * staticData.staticMap.info.width;
  staticData.staticMap.data.resize(len);

  for (uint32_t i = 0; i < len; i++) {
    if (map->data[i] == 100) {
      staticData.staticMap.data[i] = 100;
    } else if (map->data[i] >= 30) {
      staticData.staticMap.data[i] = 100;
    } else {
      staticData.staticMap.data[i] = map->data[i];
    }
  }
  // RCLCPP_INFO(this->get_logger(), "--------------------cost
  // map(100)=%d,(1~99)=%d, (0)=%d, len=%d",a,b,c, len);
  staticData.staticMap.header.stamp = map->header.stamp;
  staticData.staticMap.header.frame_id = map->header.frame_id;

  staticDataMutex.unlock();

  isStaticMapReceived = true;
}

void CostMap2DROS::laserCallback(
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
  if (!isStaticMapReceived) {
    RCLCPP_INFO(this->get_logger(),
                "no static map recevied, drop the laser scan");
    return;
  }

  // determine the robot pose in map through tf
  geometry_msgs::msg::TransformStamped transformStamped;

  // Look up for the transformation between target_frame and turtle2 frames
  // and send velocity commands for turtle2 to reach target_frame
  try {
    transformStamped =
        tfBuffer->lookupTransform("map", "laser",
                                  //"map", "base_scan",
                                  tf2::TimePoint(), tf2::durationFromSec(1.0));
  } catch (tf2::LookupException &ex) {
    RCLCPP_INFO(this->get_logger(), "transform from laser to map not ready");
    return;
  }

  if (print_laser_count_ % 300 == 0) {
    RCLCPP_INFO(this->get_logger(), "receive a scan");
  }
  print_laser_count_++;

  ObstacleData curData;

  time_t curTime((time_t)NULL);
  curData.time = curTime;
  curData.data = *scan;
  curData.sensorPoseInWorld = transformStamped;
  obstacleDataMutex.lock();
  obstacleData.push_back(curData);
  obstacleDataMutex.unlock();

  if (!isLaserAngleInitialized) {
    isLaserAngleInitialized = true;

    // laserAngles.resize(scan->ranges.size());
    cosLaserAngles.resize(scan->ranges.size());
    sinLaserAngles.resize(scan->ranges.size());

    double theta =
        scan->angle_min; // - std::fabs(scan->angle_min - scan->angle_max) / 2;
    for (unsigned int i = 0; i < scan->ranges.size(); ++i) {
      // laserAngles[i]=theta;
      cosLaserAngles[i] = cos(theta);
      sinLaserAngles[i] = sin(theta);
      theta += std::fabs(scan->angle_increment);
    }
  }
}

void CostMap2DROS::staticMapCallback(
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {
  if (isStaticMapReceived) {
    return;
  }
  // determine the robot pose in map through tf
  geometry_msgs::msg::TransformStamped transformStamped;

  try {
    transformStamped = tfBuffer->lookupTransform(
        "map", "base_link", tf2::TimePoint(), tf2::durationFromSec(1.0));
  } catch (tf2::LookupException &ex) {
    RCLCPP_INFO(this->get_logger(),
                "transform from base_link to map not ready");
    return;
  }

  if (print_map_count_ % 60 == 0) {
    RCLCPP_INFO(this->get_logger(), "receive a map");
  }
  print_map_count_++;

  staticDataMutex.lock();

  staticData.staticMap.info.resolution = map->info.resolution;
  staticData.staticMap.info.origin.position.x = map->info.origin.position.x;
  staticData.staticMap.info.origin.position.y = map->info.origin.position.y;
  staticData.staticMap.info.origin.position.z = map->info.origin.position.z;
  staticData.staticMap.info.origin.orientation.w =
      map->info.origin.orientation.w;
  staticData.staticMap.info.width = map->info.width;
  staticData.staticMap.info.height = map->info.height;
  uint32_t len =
      staticData.staticMap.info.height * staticData.staticMap.info.width;
  staticData.staticMap.data.resize(len);

  for (uint32_t i = 0; i < len; i++) {
    if (map->data[i] == 100) {
      staticData.staticMap.data[i] = 100;
    } else if (map->data[i] >= 30) {
      staticData.staticMap.data[i] = 100;
    } else {
      staticData.staticMap.data[i] = map->data[i];
    }
  }

  staticData.staticMap.header.stamp = map->header.stamp;
  staticData.staticMap.header.frame_id = map->header.frame_id;

  staticDataMutex.unlock();

  isStaticMapReceived = true;
  // just only generate the global static cost map one time
  // because the static map is not changed
  costmapGenerationCallback();
}
