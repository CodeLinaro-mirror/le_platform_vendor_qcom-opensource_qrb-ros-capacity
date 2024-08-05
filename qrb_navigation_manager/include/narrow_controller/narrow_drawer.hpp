/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_NARROW_DRAWER_HPP_
#define NAVIGATION_MANAGER_NARROW_DRAWER_HPP_

#include <opencv2/opencv.hpp>
#include "common/common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "struct_data.h"

#define WIDTH 640
#define HEIGHT 480

namespace qrb
{
namespace navigation_manager
{

/**
 * @class navigation_manager::NarrowDrawer
 * @desc Implement a narrow planner using the local laser
 * data
 */
class NarrowDrawer
{
public:
  /**
   * @desc A constructor for navigation_manager::NarrowDrawer
   */
  NarrowDrawer();

  /**
   * @desc A destructor for navigation_manager::NarrowDrawer class
   */
  ~NarrowDrawer();

  void draw_narrow(
        std::vector<navigation_manager::gline>& m_gline,
        navigation_manager::POINT& start,
        navigation_manager::POINT& end,
        navigation_manager::POINT& base_point,
        navigation_manager::POINT& anchor_point);

private:
  void draw_coordinate();
  void draw_robot();
  void draw_narrow_wall(std::vector<navigation_manager::gline>& m_gline);
  void draw_narrow_path(navigation_manager::POINT& start, navigation_manager::POINT& end);
  void draw_amr_to_base_point(navigation_manager::POINT& base_point);
  void draw_amr_to_anchor_point(navigation_manager::POINT& anchor_point);
  void draw_line(cv::Point start, cv::Point end, cv::Scalar color);
  bool get_file_name(std::string& file_name);
  void convert_to_image_point(double& x, double& y);
  void magnification(double& x, double& y);


  rclcpp::Logger logger_{ rclcpp::get_logger("narrow_drawer") };
  cv::Mat src_;
  uint32_t magnification_;
  double last_time_stampe_;
  int nav_duration_;
  std::string current_folder_;
  double origin_x_;
  double origin_y_;
};
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_NARROW_DRAWER_HPP_
