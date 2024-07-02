/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_ALIGNMENT_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_ALIGNMENT_COST_FUNCTION_HPP_

#include "binary_cost_map.hpp"
#include "grid_map_cost_function.hpp"

namespace qrb
{
namespace navigation_manager
{

/**
 * @class navigation_manager::AlignmentCostFunction
 * @desc Extend GridMapCostFunction, Evaluate whether
 * the simulated trajectory is consistent with the local path.
 */
class AlignmentCostFunction : public navigation_manager::GridMapCostFunction
{
public:
  /**
   * @desc A constructor for navigation_manager::AlignmentCostFunction
   */
  explicit AlignmentCostFunction(DWAUtil* dwa_util);

  AlignmentCostFunction();

  /**
   * @desc A destructor for navigation_manager::AlignmentCostFunction class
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
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_ALIGNMENT_COST_FUNCTION_HPP_
