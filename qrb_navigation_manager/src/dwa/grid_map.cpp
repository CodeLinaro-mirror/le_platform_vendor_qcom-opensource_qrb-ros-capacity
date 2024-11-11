/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "grid_map.hpp"

#include "rclcpp/rclcpp.hpp"

using namespace std;

namespace qrb {
namespace navigation_manager {

GridMap::GridMap() : size_x_(0), size_y_(0) {}

GridMap::GridMap(uint32_t size_x, uint32_t size_y)
    : size_x_(size_x), size_y_(size_y) {
  init_grid_map();
}

GridMap::GridMap(const GridMap &map) {
  size_y_ = map.size_y_;
  size_x_ = map.size_x_;
  cells_ = map.cells_;
}

GridMap::~GridMap() {}

void GridMap::init_grid_map() {
  // don't allow construction of zero size grid map
  RCLCPP_EXPORT(size_y_ != 0 && size_x_ != 0);
  if ((size_x_ == 0) || (size_y_ == 0)) {
    RCLCPP_ERROR(logger_, "init grid map failed due to size_x_=%u, size_y_=%u",
                 size_x_, size_y_);
    return;
  }

  RCLCPP_DEBUG(logger_, "Init grid map,size_x_=%u, size_y_=%u", size_x_,
               size_y_);
  cells_.resize(size_y_ * size_x_);

  // make each cell aware of its location in the grid
  for (uint32_t i = 0; i < size_y_; ++i) {
    for (uint32_t j = 0; j < size_x_; ++j) {
      uint32_t id = size_x_ * i + j;
      cells_[id].cell_x = j;
      cells_[id].cell_y = i;
    }
  }
}

uint32_t GridMap::get_index(uint32_t x, uint32_t y) { return size_x_ * y + x; }

GridMap &GridMap::operator=(const GridMap &map) {
  size_y_ = map.size_y_;
  size_x_ = map.size_x_;
  cells_ = map.cells_;
  return *this;
}

void GridMap::check_size(uint32_t size_x, uint32_t size_y) {
  if (cells_.size() != size_x * size_y) {
    cells_.resize(size_x * size_y);
  }

  if ((size_x_ != size_x) || (size_y_ != size_y)) {
    size_x_ = size_x;
    size_y_ = size_y;
    for (uint32_t i = 0; i < size_y_; ++i) {
      for (uint32_t j = 0; j < size_x_; ++j) {
        int index = size_x_ * i + j;
        cells_[index].cell_x = j;
        cells_[index].cell_y = i;
      }
    }
  }
}

bool GridMap::update_path_cell(Cell *current_cell, Cell *check_cell,
                               std::shared_ptr<BinaryCostMap> &costmap) {
  // if the cell is an obstacle set the max path distance
  uint32_t cell_x = check_cell->cell_x;
  uint32_t cell_y = check_cell->cell_y;
  double cost = costmap->get_cell_cost(cell_x, cell_y);

  if (cost == (double)CostMap::OBSTACLE) {
    check_cell->target_distance = obstacle_cost();
    return false;
  }

  double new_target_dist = current_cell->target_distance + 1;
  if (new_target_dist < check_cell->target_distance) {
    check_cell->target_distance = new_target_dist;
  }
  return true;
}

// reset the path or goal distance fields for all cells
void GridMap::reset_path_distance() {
  for (uint32_t i = 0; i < cells_.size(); ++i) {
    cells_[i].target_distance = invalid_cell_cost();
    cells_[i].target_mark = false;
  }
}

void GridMap::adjust_plan_resolution(
    const std::vector<point_2d> &global_plan_in,
    std::vector<point_2d> &global_plan_out, double resolution) {
  if (global_plan_in.size() == 0) {
    RCLCPP_ERROR(logger_, "Adjust plan failed due to global path size is zero");
    return;
  }
  double last_point_x = global_plan_in[0].x;
  double last_point_y = global_plan_in[0].y;
  global_plan_out.push_back(global_plan_in[0]);
  double min_sq_resolution = resolution * resolution;

  for (uint32_t i = 1; i < global_plan_in.size(); ++i) {
    double loop_point_x = global_plan_in[i].x;
    double loop_point_y = global_plan_in[i].y;
    double sq_distance =
        (loop_point_x - last_point_x) * (loop_point_x - last_point_x) +
        (loop_point_y - last_point_y) * (loop_point_y - last_point_y);
    if (sq_distance > min_sq_resolution) {
      int steps = ceil((sqrt(sq_distance)) / resolution);
      // add a point
      double delta_x = (loop_point_x - last_point_x) / steps;
      double delta_y = (loop_point_y - last_point_y) / steps;

      for (int j = 1; j < steps; ++j) {
        point_2d point;
        point.x = last_point_x + j * delta_x;
        point.y = last_point_y + j * delta_y;
        point.angle = global_plan_in[i].angle;
        global_plan_out.push_back(point);
      }
    }
    global_plan_out.push_back(global_plan_in[i]);
    last_point_x = loop_point_x;
    last_point_y = loop_point_y;
  }
}

void GridMap::set_target_cells(std::shared_ptr<BinaryCostMap> &costmap,
                               std::vector<point_2d> &global_path) {
  check_size(costmap->get_cell_x_size(), costmap->get_cell_y_size());

  bool started_path = false;
  queue<Cell *> path_distance_queue;
  std::vector<point_2d> adjusted_global_path;
  RCLCPP_DEBUG(logger_, "global_path size=%ld", global_path.size());

  adjust_plan_resolution(global_path, adjusted_global_path,
                         costmap->get_resolution());
  if (adjusted_global_path.size() != global_path.size()) {
    RCLCPP_DEBUG(logger_, "Adjusted global plan resolution, added %zu points",
                 adjusted_global_path.size() - global_path.size());
  }

  uint32_t width = costmap->get_cell_x_size();
  uint32_t height = costmap->get_cell_y_size();
  uint32_t i;
  // put global path points into local path until out of the local cost map
  for (i = 0; i < adjusted_global_path.size(); ++i) {
    double g_x = adjusted_global_path[i].x;
    double g_y = adjusted_global_path[i].y;
    uint32_t cell_x, cell_y;

    bool con1 = costmap->get_cell_index(g_x, g_y, cell_x, cell_y);
    double cost = costmap->get_cell_cost(cell_x, cell_y);
    RCLCPP_DEBUG(logger_,
                 "i=%d, con1=%d, cost=%lf, g_x=%lf,g_y=%lf, c_x=%d, c_y=%d,", i,
                 con1, cost, g_x, g_y, cell_x, cell_y);
    if (con1 && cost != (double)CostMap::UNKNOWN) {
      Cell &current_cell = get_cell(cell_x, cell_y);
      current_cell.target_distance = 0.0;
      current_cell.target_mark = true;
      path_distance_queue.push(&current_cell);
      started_path = true;
    } else if (started_path) {
      break;
    }
  }

  if (!started_path) {
    RCLCPP_ERROR(logger_,
                 "None of the %d first of %zu (%zu) points of the global plan "
                 "is in the local "
                 "costmap",
                 i, adjusted_global_path.size(), global_path.size());
    return;
  }

  compute_target_distance(path_distance_queue, costmap);
}

void GridMap::set_local_goal(std::shared_ptr<BinaryCostMap> &costmap,
                             std::vector<point_2d> &global_path) {
  check_size(costmap->get_cell_x_size(), costmap->get_cell_y_size());

  int local_goal_x = -1;
  int local_goal_y = -1;
  bool started_path = false;

  std::vector<point_2d> adjusted_global_path;
  adjust_plan_resolution(global_path, adjusted_global_path,
                         costmap->get_resolution());

  // skip global path points until out of the local cost map
  for (uint32_t i = 0; i < adjusted_global_path.size(); ++i) {
    double g_x = adjusted_global_path[i].x;
    double g_y = adjusted_global_path[i].y;
    uint32_t cell_x, cell_y;

    if (costmap->get_cell_index(g_x, g_y, cell_x, cell_y) &&
        costmap->get_cell_cost(cell_x, cell_y) != (double)CostMap::UNKNOWN) {
      local_goal_x = cell_x;
      local_goal_y = cell_y;
      started_path = true;
    } else {
      if (started_path) {
        break;
      }
    }
  }
  if (!started_path) {
    RCLCPP_ERROR(
        logger_,
        "None of the points of the global plan is in the local costmap");
    return;
  }

  queue<Cell *> path_distance_queue;
  if (local_goal_x >= 0 && local_goal_y >= 0) {
    Cell &current_cell = get_cell(local_goal_x, local_goal_y);
    current_cell.target_distance = 0.0;
    current_cell.target_mark = true;
    path_distance_queue.push(&current_cell);
  }

  compute_target_distance(path_distance_queue, costmap);
}

void GridMap::compute_target_distance(queue<Cell *> &distance_queue,
                                      std::shared_ptr<BinaryCostMap> &costmap) {
  Cell *current_cell;
  Cell *check_cell;
  uint32_t last_col = size_x_ - 1;
  uint32_t last_row = size_y_ - 1;

  while (!distance_queue.empty()) {
    current_cell = distance_queue.front();
    distance_queue.pop();

    if (current_cell->cell_x > 0) {
      check_cell = current_cell - 1;
      if (!check_cell->target_mark) {
        // set the cell is already computed
        check_cell->target_mark = true;
        if (update_path_cell(current_cell, check_cell, costmap)) {
          distance_queue.push(check_cell);
        }
      }
    }

    if (current_cell->cell_x < last_col) {
      check_cell = current_cell + 1;
      if (!check_cell->target_mark) {
        check_cell->target_mark = true;
        if (update_path_cell(current_cell, check_cell, costmap)) {
          distance_queue.push(check_cell);
        }
      }
    }

    if (current_cell->cell_y > 0) {
      check_cell = current_cell - size_x_;
      if (!check_cell->target_mark) {
        check_cell->target_mark = true;
        if (update_path_cell(current_cell, check_cell, costmap)) {
          distance_queue.push(check_cell);
        }
      }
    }

    if (current_cell->cell_y < last_row) {
      check_cell = current_cell + size_x_;
      if (!check_cell->target_mark) {
        check_cell->target_mark = true;
        if (update_path_cell(current_cell, check_cell, costmap)) {
          distance_queue.push(check_cell);
        }
      }
    }
  }
}

void GridMap::print_target_distance(queue<Cell *> &distance_queue) {
  double dist = 0;
  uint32_t x, y;

  for (uint32_t i = 0; i < cells_.size(); ++i) {
    dist = cells_[i].target_distance;
    x = i % size_x_;
    y = i / size_x_ + 1;
    RCLCPP_INFO(logger_, "Cell(index:%u, %u, %u) distance=%lf", i, x, y, dist);
  }
}

void GridMap::print_binary_map(std::shared_ptr<BinaryCostMap> &costmap) {
  /*std::string costmap_str;

 for (uint32_t i = 0; i < 200; ++i) {
   costmap_str += std::to_string(costmap->data[i]) + ",";
 }
 RCLCPP_WARN(logger_, "grid map binary costmap_str:%s", costmap_str.c_str());*/
}

void GridMap::print_global_path(std::vector<point_2d> &global_path) {
  /*std::string str;
  uint32_t size = global_path.size();
 for (uint32_t i = 0; i < size; ++i) {
   point_2d point = global_path[i];
   str += "(" + std::to_string(point.x) + "," + std::to_string(point.y) + ")";
 }
 RCLCPP_WARN(logger_, " print_global_path str:%s", str.c_str());*/
}

} // namespace navigation_manager
} // namespace qrb
