/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_GOAL_FRONT_COST_FUNCTION_HPP_
#define NAVIGATOR_GOAL_FRONT_COST_FUNCTION_HPP_

#include <vector>

#include "binary_cost_map.hpp"
#include "grid_map_cost_function.hpp"

namespace navigator
{
/**
 * @class navigator::GoalFrontCostFunction
 * @desc Evaluate the cost of sample front points in trajectory that towards the goal of local path
 * data
 */
class GoalFrontCostFunction : public navigator::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigator::GoalFrontCostFunction
   */
  explicit GoalFrontCostFunction(DWAUtil* dwa_util);

  GoalFrontCostFunction();

  /**
   * @desc A destructor for navigator::GoalFrontCostFunction class
   */
  ~GoalFrontCostFunction();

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
  rclcpp::Logger logger_{ rclcpp::get_logger("goal_front_cost_function") };
};
}  // namespace navigator
#endif  // NAVIGATOR_GOAL_FRONT_COST_FUNCTION_HPP_
