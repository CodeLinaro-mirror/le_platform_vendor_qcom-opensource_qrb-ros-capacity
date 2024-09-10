/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "grid_map_cost_function.hpp"

#include "rclcpp/rclcpp.hpp"

namespace qrb {
namespace navigation_manager {

GridMapCostFunction::GridMapCostFunction(DWAUtil *dwautil, double xshift)
    : dwa_util(dwautil), grid_map(dwautil->get_cost_map()->get_cell_x_size(),
                                  dwautil->get_cost_map()->get_cell_y_size()),
      xshift_(xshift), aggregation_type(CostAggregationType::Last) {}

GridMapCostFunction::GridMapCostFunction() {}

GridMapCostFunction::~GridMapCostFunction() {}

void GridMapCostFunction::set_target_points(
    std::vector<point_2d> target_points) {
  target_points_ = target_points;
}

double GridMapCostFunction::get_cell_cost(uint32_t cx, uint32_t cy) {
  uint32_t grid_map_x_size = grid_map.size_x_;
  uint32_t grid_map_y_size = grid_map.size_y_;
  if ((cx > grid_map_x_size) || (cy > grid_map_y_size)) {
    RCLCPP_DEBUG(logger_, "Get cell(%d, %d) from grid map(%d,%d) failed", cx,
                 cy, grid_map_x_size, grid_map_y_size);
    return grid_map.unknown_cell_cost();
  }

  Cell c = grid_map(cx, cy);
  double grid_distance = c.target_distance;
  return grid_distance;
}

void GridMapCostFunction::set_x_shift(double xshift) { xshift_ = xshift; }

double GridMapCostFunction::obstacle_cost() { return grid_map.obstacle_cost(); }

double GridMapCostFunction::invalid_cell_cost() {
  return grid_map.invalid_cell_cost();
}

double GridMapCostFunction::score_trajectory(Trajectory &traj, bool is_last) {
  double cost = 0.0;

  double px, py, pth;
  uint32_t cell_x, cell_y;
  double cell_grid_distance;

  RCLCPP_DEBUG(logger_, "traj size = %d, is_last = %d", traj.get_points_size(),
               is_last);

  for (uint32_t i = 0; i < traj.get_points_size(); ++i) {
    traj.get_point(i, px, py, pth);

    // translate point forward if specified
    if (xshift_ != 0.0) {
      RCLCPP_DEBUG(logger_, "xshift_ = %lf, px=%lf, py=%lf, pth=%lf", xshift_,
                   px, py, pth);
      px = px + xshift_ * cos(pth);
      py = py + xshift_ * sin(pth);
    }

    // If trajectory goes off the map, it is invalid
    if (dwa_util->get_cost_map()->out_of_map(px, py)) {
      // trajectory is off the map
      RCLCPP_WARN(logger_, "Off Map %f, %f", px, py);
      return (double)Invalid_Trajectory::OUT_OF_MAP;
    }

    dwa_util->get_cost_map()->get_cell_index(px, py, cell_x, cell_y);
    RCLCPP_DEBUG(logger_, "Point(%lf, %lf), cell(%u, %u)", px, py, cell_x,
                 cell_y);
    cell_grid_distance = get_cell_cost(cell_x, cell_y);

    RCLCPP_DEBUG(logger_, "dist=%lf", cell_grid_distance);

    // if a point on this trajectory is a obstacle cell or unreachable cell, it
    // may be invalid
    if (cell_grid_distance == grid_map.obstacle_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory is on obstacles");
      return (double)Invalid_Trajectory::OBSTACLE;
    } else if (cell_grid_distance == grid_map.invalid_cell_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory is unreachable");
      return (double)Invalid_Trajectory::UNREACHABLE;
    }

    if (cell_grid_distance == grid_map.unknown_cell_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory is unknown, does not affect cost");
      continue;
    }

    switch (aggregation_type) {
    case CostAggregationType::Last:
      cost = cell_grid_distance;
      break;
    case CostAggregationType::Sum:
      cost += cell_grid_distance;
      break;
    default:
      RCLCPP_WARN(logger_, "aggregation_type is invalid");
      break;
    }
  }

  RCLCPP_DEBUG(logger_, "return cost=%lf", cost);
  return cost;
}
} // namespace navigation_manager
} // namespace qrb
