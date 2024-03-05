/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_OBSTACLE_COST_FUNCTION_HPP_
#define NAVIGATOR_OBSTACLE_COST_FUNCTION_HPP_

#include "binary_cost_map.hpp"
#include "grid_map_cost_function.hpp"
#include "trajectory.hpp"

namespace navigator
{
/**
 * @class navigator::ObstacleCostFunction
 * @desc Evaluate the cost of trajectory that moves into obstacles
 */
class ObstacleCostFunction : public navigator::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigator::ObstacleCostFunction
   */
  ObstacleCostFunction(DWAUtil* dwa_util);

  ObstacleCostFunction();

  /**
   * @desc A destructor for navigator::ObstacleCostFunction class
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

  std::vector<point_2d> target_points_;
  DWAUtil* dwa_util_;
  rclcpp::Logger logger_{ rclcpp::get_logger("obstacle_cost_function") };
};
}  // namespace navigator
#endif  // NAVIGATOR_OBSTACLE_COST_FUNCTION_HPP_
