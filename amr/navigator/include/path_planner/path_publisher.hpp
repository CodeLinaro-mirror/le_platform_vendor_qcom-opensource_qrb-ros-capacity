/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_PATH_PUBLISHER
#define NAVIGATOR_PATH_PUBLISHER

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "common/common.hpp"
#include <vector>
#include <string>

namespace navigator
{
class PathPublisher : public rclcpp::Node
{
public:
  PathPublisher(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~PathPublisher();

  void publish_global_path(
    const std::vector<point_2d>& point_list, double& origin_x, double& origin_y);
  void publish_local_path(
    const std::vector<point_2d>& point_list, double& origin_x, double& origin_y);
  void publish_narrow_info(std::vector<point_2d>& point_list, bool is_area);
  void publish_real_path(const std::vector<point_2d>& point_list);

private:
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr narrow_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr area_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr real_pub_;
  rclcpp::Logger logger_{ rclcpp::get_logger("path_publisher") };
};
}
#endif