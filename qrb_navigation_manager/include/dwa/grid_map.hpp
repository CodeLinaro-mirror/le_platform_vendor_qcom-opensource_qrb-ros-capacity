/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_GIRD_MAP_HPP_
#define NAVIGATION_MANAGER_GIRD_MAP_HPP_

#include <stdint.h>

#include <queue>
#include <vector>

#include "binary_cost_map.hpp"
#include "cell.hpp"
#include "dwa_util.hpp"

using namespace std;

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::GridMap
 * @desc A grid of cells that is used to compute path or goal distances for the
 * trajectory. data
 */
class GridMap {
public:
  /**
   * @desc A constructor for navigation_manager::GridMap
   */
  GridMap();

  /**
   * @brief A constructor for navigation_manager::GridMap
   * @param size_x The width of the grid map
   * @param size_y The height of the grid map
   */
  GridMap(uint32_t size_x, uint32_t size_y);

  /**
   * @desc A destructor for navigation_manager::GridMap class
   */
  ~GridMap();

  /**
   * @desc  Copy constructor for a MapGrid
   * @param mg The MapGrid to copy
   */
  GridMap(const GridMap &gm);

  /**
   * @desc Return a map cell accessed by (col, row)
   * @param x The x coordinate of the cell
   * @param y The y coordinate of the cell
   */
  inline Cell &operator()(uint32_t x, uint32_t y) {
    return cells_[size_x_ * y + x];
  }

  /**
   * @desc  Return a map cell accessed by (col, row)
   * @param x The x coordinate of the cell
   * @param y The y coordinate of the cell
   */
  inline Cell operator()(uint32_t x, uint32_t y) const {
    return cells_[size_x_ * y + x];
  }

  /**
   * @desc  Return a map cell accessed by (col, row)
   * @param x The x coordinate of the cell
   * @param y The y coordinate of the cell
   */
  inline Cell &get_cell(uint32_t x, uint32_t y) {
    return cells_[size_x_ * y + x];
  }

  /**
   * @desc Initialize grid map
   */
  void init_grid_map();

  /**
   * @desc Get the index of a map cell
   * @param x The x coordinate of the cell
   * @param y The y coordinate of the cell
   */
  uint32_t get_index(uint32_t x, uint32_t y);

  /**
   * @desc  Assignment operator for a MapGrid
   * @param gm The MapGrid to assign from
   */
  GridMap &operator=(const GridMap &gm);

  /**
   * @desc Reset path distance value for all cells
   */
  void reset_path_distance();

  /**
   * @desc Return a value that indicates cell is a obstacle
   */
  inline double obstacle_cost() { return cells_.size(); }

  /**
   * @desc Return a value that indicates cell is not reached
   */
  double invalid_cell_cost() { return cells_.size() + 1; }

  /**
   * @desc Return a value that indicates cell is unknown
   */
  double unknown_cell_cost() { return cells_.size() + 2; }

  /**
   * @desc Used to update the distance of a cell in path distance computation
   * @param current_cell The cell we're currently in
   * @param check_cell The cell to be updated
   * @param costmap The local cost map
   */
  bool update_path_cell(Cell *current_cell, Cell *check_cell,
                        std::shared_ptr<BinaryCostMap> &costmap);

  /**
   * @desc Update what cells are considered path based on the global plan
   * @param costmap The local cost map
   * @param global_plan The global plan path
   */
  void set_target_cells(std::shared_ptr<BinaryCostMap> &costmap,
                        std::vector<point_2d> &global_plan);

  /**
   * @desc Update what cell is considered the next local goal
   * @param costmap The local cost map
   * @param global_plan The local goal point
   */
  void set_local_goal(std::shared_ptr<BinaryCostMap> &costmap,
                      std::vector<point_2d> &global_plan);

  double goal_x_;   // The goal distance was last computed
  double goal_y_;   // The goal distance was last computed
  uint32_t size_x_; // The dimensions of the grid in x direction
  uint32_t size_y_; // The dimensions of the grid in x direction

private:
  /**
   * @desc Confirm if the size is valid
   * @param x The x coordinate of the cell
   * @param y The y coordinate of the cell
   */
  void check_size(uint32_t size_x, uint32_t y_size);

  /**
   * @desc Compute the distance from cell of costmap to distance_queue
   * @param distance_queue Store the target cells
   * @param costmap The local cost map
   */
  void compute_target_distance(queue<Cell *> &distance_queue,
                               std::shared_ptr<BinaryCostMap> &costmap);

  /**
   * @desc Increase global plan resolution
   *  It is necessary when global planners is few points.
   * @param global_plan_in input
   * @param global_plan_output output
   * @param resolution desired distance between waypoints
   */
  void adjust_plan_resolution(const std::vector<point_2d> &global_plan_in,
                              std::vector<point_2d> &global_plan_out,
                              double resolution);

  void print_target_distance(queue<Cell *> &distance_queue);

  void print_binary_map(std::shared_ptr<BinaryCostMap> &costmap);
  void print_global_path(std::vector<point_2d> &global_path);

  std::vector<Cell> cells_; // Record the cells
  rclcpp::Logger logger_{rclcpp::get_logger("grid_map")};
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_GIRD_MAP_HPP_
