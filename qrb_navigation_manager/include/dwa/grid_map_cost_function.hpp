/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_GRID_MAP_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_GRID_MAP_COST_FUNCTION_HPP_

#include <stdint.h>

#include <vector>

#include "binary_cost_map.hpp"
#include "grid_map.hpp"
#include "trajectory.hpp"
#include "trajectory_cost_function.hpp"

using namespace std;

namespace qrb {
namespace navigation_manager {

/**
 * when scoring a trajectory according to the cost values in the grid map, we
 * can use the last point (Last) or the sum for all points(Sum)
 */
enum CostAggregationType { Last, Sum };

/**
 * @class navigation_manager::GridMapCostFunction
 * @desc This class provides cost based on a grid map
 */
class GridMapCostFunction : public TrajectoryCostFunction {
public:
  /**
   * @desc A constructor for navigation_manager::GridMapCostFunction
   */
  GridMapCostFunction(DWAUtil *dwa_util, double xshift = 0.5);

  GridMapCostFunction();

  /**
   * @desc A destructor for navigation_manager::GridMapCostFunction class
   */
  ~GridMapCostFunction();

  /**
   * @desc Set target points to calculate the distance
   * @param target_points The sample points of local path or local goal point
   */
  void set_target_points(std::vector<point_2d> target_points);

  /**
   * @desc Set the x direction distance for front point
   * @param xshift The x direction distance
   */
  void set_x_shift(double xshift);

  /**
   * @desc Score the trajectory
   * @param trajectory The trajectory
   */
  double score_trajectory(Trajectory &trajectory, bool is_last);

  /**
   * @desc Return a value that indicates cell is in obstacle
   */
  double obstacle_cost();

  /**
   * @desc Return a value indicating cell was not reached
   */
  double invalid_cell_cost();

  /**
   * @desc Get the cost of cell
   * @param cx The index of x direction cell
   * @param cy The index of y direction cell
   */
  double get_cell_cost(uint32_t cx, uint32_t cy);

  GridMap grid_map;
  DWAUtil *dwa_util;
  CostAggregationType aggregation_type;

private:
  std::vector<point_2d> target_points_;
  // xshift is used to compute the front goal or aligment cost
  double xshift_;

  rclcpp::Logger logger_{rclcpp::get_logger("grid_map_cost_function")};
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_GRID_MAP_COST_FUNCTION_HPP_
