/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_TWIRLING_COST_FUNCTION_HPP_
#define NAVIGATOR_TWIRLING_COST_FUNCTION_HPP_

#include <trajectory_cost_function.hpp>

#include "trajectory.hpp"

namespace navigator
{
/**
 * @class navigator::TwirlingCostFunction
 * @desc Evaluate the cost of sample points in trajectory that angle is the smallest
 * data
 */
class TwirlingCostFunction : public TrajectoryCostFunction
{
public:
  /**
   * @desc A constructor for navigator::TwirlingCostFunction
   */
  TwirlingCostFunction();

  /**
   * @desc A destructor for navigator::TwirlingCostFunction class
   */
  ~TwirlingCostFunction();

  /**
   * @desc Score the trajectory
   * @param trajectory The trajectory
   */
  double score_trajectory(Trajectory& trajectory);

  bool prepare()
  {
    return true;
  };
};
}  // namespace navigator
#endif  // NAVIGATOR_TWIRLING_COST_FUNCTION_HPP_
