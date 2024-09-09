/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_TWIRLING_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_TWIRLING_COST_FUNCTION_HPP_

#include <trajectory_cost_function.hpp>

#include "trajectory.hpp"

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::TwirlingCostFunction
 * @desc Evaluate the cost of sample points in trajectory that angle is the
 * smallest data
 */
class TwirlingCostFunction : public TrajectoryCostFunction {
public:
  /**
   * @desc A constructor for navigation_manager::TwirlingCostFunction
   */
  TwirlingCostFunction();

  /**
   * @desc A destructor for navigation_manager::TwirlingCostFunction class
   */
  ~TwirlingCostFunction();

  /**
   * @desc Score the trajectory
   * @param trajectory The trajectory
   */
  double score_trajectory(Trajectory &trajectory, bool is_last);

  bool prepare() { return true; };
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_TWIRLING_COST_FUNCTION_HPP_
