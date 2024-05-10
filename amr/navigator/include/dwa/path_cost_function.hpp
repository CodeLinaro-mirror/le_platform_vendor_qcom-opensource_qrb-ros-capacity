/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_PATH_COST_FUNCTION_HPP_
#define NAVIGATOR_PATH_COST_FUNCTION_HPP_

#include <vector>

#include "binary_cost_map.hpp"
#include "dwa_util.hpp"
#include "grid_map_cost_function.hpp"

namespace navigator
{
/**
 * @class navigator::PathCostFunction
 * @desc Evaluate the cost of sample points in trajectory that approaching global plan path
 * data
 */
class PathCostFunction : public navigator::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigator::PathCostFunction
   */
  explicit PathCostFunction(DWAUtil* dwa_util);

  PathCostFunction();

  /**
   * @desc A destructor for navigator::PathCostFunction class
   */
  ~PathCostFunction();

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
  rclcpp::Logger logger_{ rclcpp::get_logger("path_cost_function") };
};
}  // namespace navigator
#endif  // NAVIGATOR_PATH_COST_FUNCTION_HPP_
