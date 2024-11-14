/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>
#include <time.h>

#include "semantic_navigation_service_msgs/srv/semantic_navigation.hpp"
#include "semantic_navigation_service_msgs/msg/item_nav.hpp"

#include "map_service_interface/srv/map_query_service.hpp"
//#include "map_service_interface/msg/item_pose.hpp" 
#include "map_service_interface/msg/attribute_data.hpp"
#include "map_service_interface/msg/attributes.hpp"
#include "map_service_interface/msg/edges.hpp"
#include "map_service_interface/msg/nodes.hpp"

#include "rvSeNav.h"

class SemanticNavigationNode : public rclcpp::Node
{
public:
  SemanticNavigationNode(std::string node_name);
  ~SemanticNavigationNode();
  void query(const std::shared_ptr<semantic_navigation_service_msgs::srv::SemanticNavigation::Request> request,
          std::shared_ptr<semantic_navigation_service_msgs::srv::SemanticNavigation::Response>      response);

private:
  int log_level_;
  std::string config_file_path_;
  std::string costmap_topic_;
  std::string node_name_;
  rvSeNav * senav_obj_ptr_;

  std::mutex costmap_locker_;
  nav_msgs::msg::OccupancyGrid costmap_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  void costmap_callback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr &costmap);

  rclcpp::Service<semantic_navigation_service_msgs::srv::SemanticNavigation>::SharedPtr query_service_;
 
  rclcpp::Client<map_service_interface::srv::MapQueryService>::SharedPtr map_query_service_client_;

  std::shared_ptr<rclcpp::Node> node_;
   
  bool covert_item_name( const std::vector<std::string> input, std::vector<std::string>& output_area, std::vector<std::string> & output_asile );
  bool get_item_info( const std::vector<std::string> input_intems, std::vector<ReqSeNavGoal>& reqItemList, rvPose6DYPRT& end );


  inline  bool transforInt8toFloat(std::vector<int8_t> int8Data, std::vector<float> & floatData, uint16_t length)
  {
    if(floatData.size() != 0)
       floatData.clear();
    if(int8Data.size() == 0 || (int8Data.size() % sizeof(float) != 0))
       return false;
    floatData.resize(int8Data.size() / sizeof(float));
    memcpy(floatData.data(), int8Data.data(), int8Data.size());
    return true;
  }
};
