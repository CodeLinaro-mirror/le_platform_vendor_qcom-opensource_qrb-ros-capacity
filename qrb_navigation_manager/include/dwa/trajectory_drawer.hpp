/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_TRAJECTORY_DRAWER_HPP_
#define NAVIGATION_MANAGER_TRAJECTORY_DRAWER_HPP_

#include <opencv2/opencv.hpp>
#include "trajectory.hpp"
#include "common/common.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::TrajectoryDrawer
 * @desc Implement a local planner using the Dynamic Window Approach
 * data
 */
class TrajectoryDrawer {
public:
  /**
   * @desc A constructor for navigation_manager::TrajectoryDrawer
   */
  TrajectoryDrawer();

  /**
   * @desc A destructor for navigation_manager::TrajectoryDrawer class
   */
  ~TrajectoryDrawer();

  void show_trajectories();
  void draw_trajectories(vector<point_2d> global_path, Trajectory best_traj,
                         vector<Trajectory> sim_trajs);

private:
  void draw_global_path(vector<point_2d> path);
  void draw_simulation_trajectories(vector<Trajectory> trajs);
  void draw_trajectory(Trajectory traj, cv::Scalar color);
  void draw_line(cv::Point start, cv::Point end, cv::Scalar color);
  void draw_arc(cv::Point center, int radius, cv::Point start, cv::Point end,
                cv::Scalar color);
  bool get_file_name(string &file_name);
  void convert_to_image_point(double &x, double &y);
  void magnification(double &x, double &y);
  void draw_amr_angle(Trajectory traj);

  rclcpp::Logger logger_{rclcpp::get_logger("trajectory_drawer")};
  cv::Mat src_;
  uint32_t magnification_;
  double last_time_stampe_;
  int nav_duration_;
  string current_folder_;
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_TRAJECTORY_DRAWER_HPP_
