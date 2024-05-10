/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "obstacle_cost_function.hpp"

#include "rclcpp/rclcpp.hpp"

namespace navigator
{
ObstacleCostFunction::ObstacleCostFunction(DWAUtil* dwa_util)
       : dwa_util_(dwa_util),
       GridMapCostFunction(dwa_util)
{
  uint32_t x = dwa_util_->get_cost_map()->get_cell_x_size();
  uint32_t y = dwa_util_->get_cost_map()->get_cell_y_size();
  RCLCPP_DEBUG(logger_, "ObstacleCostFunction, init cells x=%d, y=%d", x, y);
}

ObstacleCostFunction::ObstacleCostFunction()
{
}

ObstacleCostFunction::~ObstacleCostFunction()
{
}

bool ObstacleCostFunction::prepare()
{
  RCLCPP_DEBUG(logger_, "Reset gird map for obstacle cost");
  grid_map.reset_path_distance();
  std::shared_ptr<BinaryCostMap> costmap = dwa_util_->get_cost_map();
  grid_map.set_target_cells(costmap, target_points_);
  return true;
}

void ObstacleCostFunction::set_target_points(std::vector<point_2d> target_points)
{
  target_points_ = target_points;
}

double ObstacleCostFunction::score_trajectory(Trajectory& traj)
{
  double cost = 0.0;

  double px, py, pth;
  uint32_t cell_x, cell_y;
  double cell_grid_distance;

  for (uint32_t i = 0; i < traj.get_points_size(); ++i) {
    traj.get_point(i, px, py, pth);
    // If trajectory goes off the map, it is invalid
    if (dwa_util_->get_cost_map()->out_of_map(px, py)) {
      // trajectory is off the map
      RCLCPP_WARN(logger_, "Off Map %f, %f", px, py);
      return (double)Invalid_Trajectory::OUT_OF_MAP;
    }

    dwa_util_->get_cost_map()->get_cell_index(px, py, cell_x, cell_y);

    cell_grid_distance = get_cell_cost(cell_x, cell_y);

    RCLCPP_DEBUG(logger_,
        "Point(%lf, %lf), cell(%u, %u), dist=%lf", px, py, cell_x, cell_y, cell_grid_distance);

    // if a point on this trajectory is a obstacle cell or unreachable cell, it may be invalid
    if (cell_grid_distance == grid_map.obstacle_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory on obstacles");
      return (double)Invalid_Trajectory::OBSTACLE;
    } else if (cell_grid_distance == grid_map.invalid_cell_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory unreachable");
      return (double)Invalid_Trajectory::UNREACHABLE;
    }

    switch(aggregation_type) {
      case CostAggregationType::Last:
        if (cell_grid_distance != 0) {
          cost = 1.0 / cell_grid_distance;
        } else {
          cost = cell_grid_distance;
        }
        break;
      case CostAggregationType::Sum:
        // The closer the obstacle is, the greater the cost
        if (cell_grid_distance != 0) {
          cost += 1.0 / cell_grid_distance;
        } else {
          cost += cell_grid_distance;
        }
        break;
      default:
         RCLCPP_WARN(logger_, "aggregation_type is invalid");
         break;
    }
  }

  RCLCPP_DEBUG(logger_, "return cost=%lf", cost);
  return cost;
}
void ObstacleCostFunction::print_binary_map()
{
   /*std::shared_ptr<BinaryCostMap>* costmap = dwa_util_->get_cost_map();

   std::string costmap_str;

  for (uint32_t i = 0; i < 200; ++i) {
    costmap_str += std::to_string(costmap->data[i]) + ",";
  }
  RCLCPP_WARN(logger_, "=====binary costmap_str:%s", costmap_str.c_str());*/
}
}  // namespace navigator
