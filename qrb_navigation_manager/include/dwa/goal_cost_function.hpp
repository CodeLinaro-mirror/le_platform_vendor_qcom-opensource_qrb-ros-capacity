/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_GOAL_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_GOAL_COST_FUNCTION_HPP_

#include "binary_cost_map.hpp"
#include "grid_map_cost_function.hpp"

namespace qrb
{
namespace navigation_manager
{

/**
 * @class navigation_manager::GoalCostFunction
 * @desc Evaluate the cost of sample points in trajectory that towards the goal of local path
 * data
 */
class GoalCostFunction : public navigation_manager::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigation_manager::GoalCostFunction
   */
  explicit GoalCostFunction(DWAUtil* dwa_util);

  GoalCostFunction();

  /**
   * @desc A destructor for navigation_manager::GoalCostFunction class
   */
  ~GoalCostFunction();

  /**
   * @desc Set target points to calculate the distance
   * @param target_points The sample points of local path or local goal point
   */
  void set_target_points(std::vector<point_2d> target_points);

private:
  /**
   * @desc Compute the distances between cells on gird map
   */
  bool prepare();

  std::vector<point_2d> target_points_;
  DWAUtil* dwa_util_;
  rclcpp::Logger logger_{ rclcpp::get_logger("goal_cost_function") };
};
}  // namespace navigation_manager
}  // namesapce qrb
#endif  // NAVIGATION_MANAGER_GOAL_COST_FUNCTION_HPP_
