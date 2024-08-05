/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_OBSTACLE_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_OBSTACLE_COST_FUNCTION_HPP_

#include "binary_cost_map.hpp"
#include "grid_map_cost_function.hpp"
#include "trajectory.hpp"

#define BASE_SHAPE_CIRCLE false
#define BASE_SHAPE_CIRCLE_R 0.25  //the radius of circle is 0.25 meter
#define BASE_SHAPE_LENGTH 0.8   //meter
#define BASE_SHAPE_WIDTH 0.5   //meter
#define BASE_SHAPE_SAMPLE_COUNT 32

namespace qrb
{
namespace navigation_manager
{

/**
 * @class navigation_manager::ObstacleCostFunction
 * @desc Evaluate the cost of trajectory that moves into obstacles
 */
class ObstacleCostFunction : public navigation_manager::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigation_manager::ObstacleCostFunction
   */
  ObstacleCostFunction(DWAUtil* dwa_util);

  ObstacleCostFunction();

  /**
   * @desc A destructor for navigation_manager::ObstacleCostFunction class
   */
  ~ObstacleCostFunction();

  /**
   * @desc Score the trajectory
   * if trajectory is not in obstacle, return socre
   * if trajectory is in obstacle, return negative value
   * @param trajectory The trajectory
   */
  double score_trajectory(Trajectory& trajectory);

  /**
   * @desc Compute the distances between cells on gird map
   */
  bool prepare();

  /**
   * @desc Set target points to calculate the distance
   * @param target_points The sample points of local path or local goal point
   */
  void set_target_points(std::vector<point_2d> target_points);

  void print_binary_map();
private:

  void get_base_shape(
    double px, double py, double pth, vector<point_2d>& shape);
  void get_circle_shape(
    double px, double py, double pth, vector<point_2d>& shape);
  void get_rect_shape(
    double px, double py, double pth, vector<point_2d>& shape);
  void convert_coordinate_from_base_2_map(
    double x, double y, double px, double py, double pth, point_2d& p);
  void sample_base_shape_point(point_2d& p1, point_2d& p2, vector<point_2d>& shape);
  void compute_and_insert_point(vector<point_2d>& points);
  void compute_middle_point(point_2d& start, point_2d& end, point_2d& point);
  void insert_point(point_2d& point, vector<point_2d>& points, uint32_t index);
  uint32_t get_insert_index(vector<point_2d>& points, point_2d& point);
  bool is_same_position(point_2d& p1, point_2d& p2);

  void add_base_shape_to_trajectory(
    double px, double py, double pth, vector<point_2d>& shape, Trajectory& traj);

  std::vector<point_2d> target_points_;
  DWAUtil* dwa_util_;
  uint32_t sample_point_count_;
  rclcpp::Logger logger_{ rclcpp::get_logger("obstacle_cost_function") };
};
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_OBSTACLE_COST_FUNCTION_HPP_
