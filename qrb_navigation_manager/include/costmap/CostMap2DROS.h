/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_COST_MAP_2D_ROS_H_
#define NAVIGATION_MANAGER_COST_MAP_2D_ROS_H_

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>
#include <time.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rvCostmapGenerator.h"

#define DEBUG_VIEWER
#define DEBUG_LOGGING
//these values are decided by base structure and laser
//for a3 laser, 1800 dots in a cricle scan
#define LASER_SCAN_MIN_ANGLE 500  //80 degree
#define LASER_SCAN_MAX_ANGLE 1300 //280 degree

using namespace std::chrono_literals;

using std::placeholders::_1;

class CostMap2DROS : public rclcpp::Node
{
  struct ObstacleData
  {
    time_t time;
    sensor_msgs::msg::LaserScan data;
    geometry_msgs::msg::TransformStamped sensorPoseInWorld;
  };

  struct StaticData
  {
    nav_msgs::msg::OccupancyGrid staticMap;
  };

public:
  CostMap2DROS(std::string confPath, std::string name) : Node(name)
  {
    // s0: load parameters for initialization
    RCLCPP_INFO(this->get_logger(), "root configuration path is : %s\n", confPath.c_str());
    isStaticMapReceived = false;
    if (name == "global_static_costmap") {
      RCLCPP_INFO(this->get_logger(), "current configuration is %s", name.c_str());
      static_ = true;
    } else {
      RCLCPP_INFO(this->get_logger(), "current configuration is %s", name.c_str());
      static_ = false;
    }
    name_ = name;
    bool initFlag = initParameter(confPath);
    rvCostMapObj = rvCOSTMAP_Initialize(confPath.c_str());
    if (rvCostMapObj == NULL || !initFlag) {
      printf(
          "Failed to do initilization of rvCostMapObj OR failed to initialize parameter for cost "
          "map ROS warpper and will return!\n");
      RCLCPP_ERROR(this->get_logger(), "Failed to do initilization of rvCostMapObj ");
      while (1) {
      }
    }

    // s1: init costmap conversion tale from unsigned char to int8_t
    conversionTableGeneration();

    // s2: publisher definition
    if (static_) {
      RCLCPP_INFO(this->get_logger(), "create global static costmap publisher");
      this->costmapPub =
        this->create_publisher<nav_msgs::msg::OccupancyGrid>("/global_costmap/static_costmap", 10);
    } else {
      RCLCPP_INFO(this->get_logger(), "create global or local costmap publisher");
      this->costmapPub =
        this->create_publisher<nav_msgs::msg::OccupancyGrid>(costmapTopicName, costmapPublishFreq);
    }

    // s3: callback function to process map
    tfBuffer = std::make_shared<tf2_ros::Buffer>(get_clock());
    auto timerInterface = std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(),
                                                                    get_node_timers_interface());
    tfBuffer->setCreateTimerInterface(timerInterface);
    tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);

    if (static_) {
      RCLCPP_INFO(this->get_logger(), "create static map subscriber");
      mapSubscription = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/static_map", 10, std::bind(&CostMap2DROS::staticMapCallback, this, _1));
    } else {
      RCLCPP_INFO(this->get_logger(), "create map subscriber");
      mapSubscription = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10, std::bind(&CostMap2DROS::mapCallback, this, _1));
    }

    // s4: callback function to process laser scan and tf
    if (!static_) {
      RCLCPP_INFO(this->get_logger(), "create laser subscriber");
      laserSubscription = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), std::bind(&CostMap2DROS::laserCallback, this, _1));
    }

    // s5: timer to triggle costmap generation
    if (!static_) {
      RCLCPP_INFO(this->get_logger(), "create %d ms timer to generate the costmap", timeDuration1);
      std::chrono::milliseconds timer1(timeDuration1);
      timer4costmapGeneration =
        this->create_wall_timer(timer1, std::bind(&CostMap2DROS::costmapGenerationCallback, this));
    }

    if (static_) {
      RCLCPP_INFO(this->get_logger(), "create 5000 ms timer to publish static costmap");
      std::chrono::milliseconds timer3(5000);
      costmapPublisherTimer =
        this->create_wall_timer(timer3, std::bind(&CostMap2DROS::costmapPublisher, this));
    } else {
      RCLCPP_INFO(this->get_logger(), "create %d ms timer to publish static costmap", timeDuration2);
      std::chrono::milliseconds timer2(timeDuration2);
      costmapPublisherTimer =
        this->create_wall_timer(timer2, std::bind(&CostMap2DROS::costmapPublisher, this));
    }
  }

  ~CostMap2DROS()
  {
    rvCOSTMAP_Deinitialize(rvCostMapObj);
    rvCostMapObj = NULL;
  }

  bool initParameter(std::string path);

  nav_msgs::msg::OccupancyGrid getCostmap();

  rvCOSTMAP* rvCostMapObj;

private:
  // rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmapPub;

  std::shared_ptr<tf2_ros::Buffer> tfBuffer;
  std::shared_ptr<tf2_ros::TransformListener> tfListener;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mapSubscription;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laserSubscription;
  rclcpp::TimerBase::SharedPtr timer4costmapGeneration;
  rclcpp::TimerBase::SharedPtr costmapPublisherTimer;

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
  nav_msgs::msg::OccupancyGrid costMap;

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
  void mapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);
  void staticMapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);

  // conversion map table from unsigned char to int8_t
  void conversionTableGeneration();
  char costmapConversionTable[256];
  uint64_t print_map_count_;
  uint64_t print_laser_count_;
  std::string name_;
  bool static_;
};
#endif  // NAVIGATION_MANAGER_COST_MAP_2D_ROS_H_
