/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "goal_cost_function.hpp"

namespace qrb {
namespace navigation_manager {

GoalCostFunction::GoalCostFunction(DWAUtil *dwa_util)
    : dwa_util_(dwa_util), GridMapCostFunction(dwa_util) {
  uint32_t x = dwa_util_->get_cost_map()->get_cell_x_size();
  uint32_t y = dwa_util_->get_cost_map()->get_cell_y_size();
  RCLCPP_DEBUG(logger_, "GoalCostFunction, init cells x=%d, y=%d", x, y);
}

GoalCostFunction::GoalCostFunction() {}

GoalCostFunction::~GoalCostFunction() {}

bool GoalCostFunction::prepare() {
  grid_map.reset_path_distance();
  std::shared_ptr<BinaryCostMap> costmap = dwa_util_->get_cost_map();
  // grid_map.set_local_goal(costmap, target_points_);
  // maybe this is better, but it is not correct.
  // so we need adjust the score of cost function
  grid_map.set_target_cells(costmap, target_points_);
  return true;
}

void GoalCostFunction::set_target_points(std::vector<point_2d> target_points) {
  target_points_ = target_points;
}
} // namespace navigation_manager
} // namespace qrb
