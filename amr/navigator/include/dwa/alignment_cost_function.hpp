/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_ALIGNMENT_COST_FUNCTION_HPP_
#define NAVIGATOR_ALIGNMENT_COST_FUNCTION_HPP_

#include "binary_cost_map.hpp"
#include "grid_map_cost_function.hpp"

namespace navigator
{
/**
 * @class navigator::AlignmentCostFunction
 * @desc Extend GridMapCostFunction, Evaluate whether
 * the simulated trajectory is consistent with the local path.
 */
class AlignmentCostFunction : public navigator::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigator::AlignmentCostFunction
   */
  explicit AlignmentCostFunction(DWAUtil* dwa_util);

  AlignmentCostFunction();

  /**
   * @desc A destructor for navigator::AlignmentCostFunction class
   */
  ~AlignmentCostFunction();

  /**
   * @desc  Set the traget points
   * @param target_points The target points, such as local path or local target point
   */
  void set_target_points(std::vector<point_2d> target_points);

private:
  /**
   * @desc Compute the distances between cells on gird map
   */
  bool prepare();

  std::vector<point_2d> target_points_;  // stores target points
  DWAUtil* dwa_util_;
  rclcpp::Logger logger_{ rclcpp::get_logger("alignment_cost_function") };
};
}  // namespace navigator
#endif  // NAVIGATOR_ALIGNMENT_COST_FUNCTION_HPP_
