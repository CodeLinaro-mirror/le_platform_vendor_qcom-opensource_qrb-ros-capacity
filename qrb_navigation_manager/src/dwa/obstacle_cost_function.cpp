/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "obstacle_cost_function.hpp"

#include "rclcpp/rclcpp.hpp"

namespace qrb {
namespace navigation_manager {

ObstacleCostFunction::ObstacleCostFunction(DWAUtil *dwa_util)
    : dwa_util_(dwa_util), GridMapCostFunction(dwa_util) {
  uint32_t x = dwa_util_->get_cost_map()->get_cell_x_size();
  uint32_t y = dwa_util_->get_cost_map()->get_cell_y_size();
  RCLCPP_DEBUG(logger_, "ObstacleCostFunction, init cells x=%d, y=%d", x, y);
  compute_max_radius();
}

ObstacleCostFunction::ObstacleCostFunction() {}

ObstacleCostFunction::~ObstacleCostFunction() {}

bool ObstacleCostFunction::prepare() {
  RCLCPP_DEBUG(logger_, "Reset gird map for obstacle cost");
  grid_map.reset_path_distance();
  std::shared_ptr<BinaryCostMap> costmap = dwa_util_->get_cost_map();
  grid_map.set_target_cells(costmap, target_points_);
  return true;
}

void ObstacleCostFunction::set_target_points(
    std::vector<point_2d> target_points) {
  target_points_ = target_points;
}

double ObstacleCostFunction::score_trajectory(Trajectory &traj, bool is_last) {
  double cost = 0.0;
  double shape_cost = 0.0;
  double px, py, pth;
  uint32_t cell_x, cell_y;
  double cell_grid_distance;

  compute_max_radius(is_last);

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

    RCLCPP_DEBUG(logger_, "Point(%lf, %lf), cell(%u, %u), dist=%lf", px, py,
                 cell_x, cell_y, cell_grid_distance);

    // if a point on this trajectory is a obstacle cell or unreachable cell, it
    // may be invalid
    if (cell_grid_distance == grid_map.obstacle_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory(%lf, %lf) is on obstacles", px, py);
      return (double)Invalid_Trajectory::OBSTACLE;
    } else if (cell_grid_distance == grid_map.invalid_cell_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory(%lf, %lf) is unreachable", px, py);
      return (double)Invalid_Trajectory::UNREACHABLE;
    }

    // Get the points of scope from the current point
    vector<point_2d> shape;
    get_base_shape(px, py, pth, shape, is_last);
    compute_base_shape_cost(px, py, pth, shape_cost, is_last);
    add_base_shape_to_trajectory(shape, traj);

    if (cell_grid_distance == grid_map.unknown_cell_cost()) {
      RCLCPP_DEBUG(logger_, "Trajectory is unknown, does not affect cost");
      continue;
    }

    switch (aggregation_type) {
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

  RCLCPP_DEBUG(logger_, "traj_id=%d, cost=%lf, shape cost=%lf, size=%d",
               traj.get_id(), cost, shape_cost, traj.get_points_size());
  traj.set_shape_cost(shape_cost);
  return cost;
}
void ObstacleCostFunction::print_binary_map() {
  /*std::shared_ptr<BinaryCostMap>* costmap = dwa_util_->get_cost_map();

  std::string costmap_str;

 for (uint32_t i = 0; i < 200; ++i) {
   costmap_str += std::to_string(costmap->data[i]) + ",";
 }
 RCLCPP_WARN(logger_, "=====binary costmap_str:%s", costmap_str.c_str());*/
}

void ObstacleCostFunction::get_base_shape(double px, double py, double pth,
                                          vector<point_2d> &shape,
                                          bool is_last) {
  if (BASE_SHAPE_CIRCLE) {
    get_circle_shape(px, py, pth, shape);
  } else {
    get_rect_shape(px, py, pth, shape, is_last);
  }
}

void ObstacleCostFunction::get_circle_shape(double px, double py, double pth,
                                            vector<point_2d> &shape) {
  double x, y;
  double sample_angle;
  double interval = M_PI * 2 / BASE_SHAPE_SAMPLE_COUNT;
  for (uint32_t i = 0; i < BASE_SHAPE_SAMPLE_COUNT; i++) {
    sample_angle = interval * i;
    x = px + BASE_SHAPE_CIRCLE_R * sin(sample_angle);
    y = py + BASE_SHAPE_CIRCLE_R * cos(sample_angle);
    point_2d p;
    p.x = x;
    p.y = y;
    shape.push_back(p);
  }
}

void ObstacleCostFunction::get_rect_shape(double px, double py, double pth,
                                          vector<point_2d> &shape,
                                          bool is_last) {
  double width, length;
  if (is_last) {
    width = BASE_SHAPE_WIDTH;
    length = BASE_SHAPE_LENGTH;
  } else {
    width = BASE_SHAPE_WIDTH + EMERGENCY_BRAKING_THRESHOLD;
    length = BASE_SHAPE_LENGTH + EMERGENCY_BRAKING_THRESHOLD;
  }
  double x1 = length / 2;
  double y1 = width / 2;
  double x2 = -length / 2;
  double y2 = width / 2;
  double x3 = -length / 2;
  double y3 = -width / 2;
  double x4 = length / 2;
  double y4 = -width / 2;

  point_2d p1;
  convert_coordinate_from_base_2_map(x1, y1, px, py, pth, p1);
  point_2d p2;
  convert_coordinate_from_base_2_map(x2, y2, px, py, pth, p2);
  sample_base_shape_point(p1, p2, shape);
  point_2d p3;
  convert_coordinate_from_base_2_map(x3, y3, px, py, pth, p3);
  sample_base_shape_point(p2, p3, shape);
  point_2d p4;
  convert_coordinate_from_base_2_map(x4, y4, px, py, pth, p4);
  sample_base_shape_point(p3, p4, shape);
  point_2d p5;
  convert_coordinate_from_base_2_map(x1, y1, px, py, pth, p5);
  sample_base_shape_point(p4, p5, shape);
}

void ObstacleCostFunction::convert_coordinate_from_base_2_map(
    double x, double y, double px, double py, double pth, point_2d &p) {
  p.x = px + x * cos(pth) - y * sin(pth);
  p.y = py + x * sin(pth) + y * cos(pth);
}

void ObstacleCostFunction::sample_base_shape_point(point_2d &start,
                                                   point_2d &end,
                                                   vector<point_2d> &shape) {
  sample_point_count_ = 2;
  // compute the path of two points
  vector<point_2d> tmp;
  tmp.push_back(start);
  tmp.push_back(end);

  if (sample_point_count_ < (BASE_SHAPE_SAMPLE_COUNT / 4)) {
    compute_and_insert_point(tmp);
  }

  // add points to follow path
  uint32_t len = tmp.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p;
    p.x = tmp[i].x;
    p.y = tmp[i].y;
    shape.push_back(p);
  }
}

void ObstacleCostFunction::compute_and_insert_point(vector<point_2d> &points) {
  vector<point_2d> tmp;
  tmp.assign(points.begin(), points.end());
  sample_point_count_++;
  uint32_t len = tmp.size();
  for (uint32_t i = 0; i < (len - 1); i++) {
    point_2d start = tmp[i];
    point_2d end = tmp[i + 1];
    point_2d middle_point;
    compute_middle_point(start, end, middle_point);
    uint32_t index = get_insert_index(points, end);
    if (index != 0) {
      insert_point(middle_point, points, index);
    } else {
      RCLCPP_ERROR(logger_, "Index is invalid, ignore.............");
      continue;
    }
  }

  if (sample_point_count_ < (BASE_SHAPE_SAMPLE_COUNT / 4)) {
    RCLCPP_DEBUG(logger_, "sample_point_count_=%d, continue...",
                 sample_point_count_);
    compute_and_insert_point(points);
  } else {
    RCLCPP_DEBUG(logger_, "sample_point_count_=%d, complete sample",
                 sample_point_count_);
  }
}

void ObstacleCostFunction::compute_middle_point(point_2d &start, point_2d &end,
                                                point_2d &point) {
  point.x = (start.x + end.x) / 2;
  point.y = (start.y + end.y) / 2;
}

// insert point before the index
void ObstacleCostFunction::insert_point(point_2d &point,
                                        vector<point_2d> &points,
                                        uint32_t index) {
  points.insert(points.begin() + index, point);
}

uint32_t ObstacleCostFunction::get_insert_index(vector<point_2d> &points,
                                                point_2d &point) {
  uint32_t len = points.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p = points[i];
    if (is_same_position(p, point)) {
      return i;
    }
  }
  return 0;
}

bool ObstacleCostFunction::is_same_position(point_2d &p1, point_2d &p2) {
  RCLCPP_DEBUG(logger_, "p1(%f,%f,%f), p2(%f,%f,%f)", p1.x, p1.y, p1.angle,
               p2.x, p2.y, p2.angle);
  if ((p1.x == p2.x) && (p1.y == p2.y)) {
    return true;
  }
  return false;
}

void ObstacleCostFunction::add_base_shape_to_trajectory(vector<point_2d> &shape,
                                                        Trajectory &traj) {
  uint32_t len = shape.size();
  for (uint32_t i = 0; i < len; i++) {
    traj.add_shape_point(shape[i].x, shape[i].y, shape[i].angle);
  }
}

void ObstacleCostFunction::compute_base_shape_cost(double px, double py,
                                                   double pth,
                                                   vector<point_2d> &shape,
                                                   double &shape_cost) {
  double shape_x, shape_y;
  uint32_t shape_cell_x, shape_cell_y;
  double shape_cell_grid_distance;

  uint32_t len = shape.size();
  for (uint32_t j = 0; j < len; j++) {
    shape_x = shape[j].x;
    shape_y = shape[j].y;

    dwa_util_->get_cost_map()->get_cell_index(shape_x, shape_y, shape_cell_x,
                                              shape_cell_y);
    shape_cell_grid_distance = get_cell_cost(shape_cell_x, shape_cell_y);

    RCLCPP_DEBUG(logger_, "Shape(%lf, %lf), cell(%u, %u), dist=%lf", shape_x,
                 shape_y, shape_cell_x, shape_cell_y, shape_cell_grid_distance);

    // if the scope of base is a obstacle cell or unreachable cell, it may be
    // invalid
    if (shape_cell_grid_distance == grid_map.obstacle_cost()) {
      RCLCPP_DEBUG(logger_, "Shape(%lf, %lf) is on obstacles", shape_x,
                   shape_y);
      shape_cost++;
    } else if (shape_cell_grid_distance == grid_map.invalid_cell_cost()) {
      RCLCPP_DEBUG(logger_, "Shape(%lf, %lf) is unreachable", shape_x, shape_y);
    }
  }
}

void ObstacleCostFunction::compute_base_shape_cost(double px, double py,
                                                   double pth,
                                                   double &shape_cost,
                                                   bool is_last) {
  double width, length;
  if (is_last) {
    width = BASE_SHAPE_WIDTH;
    length = BASE_SHAPE_LENGTH;
  } else {
    width = BASE_SHAPE_WIDTH + EMERGENCY_BRAKING_THRESHOLD;
    length = BASE_SHAPE_LENGTH + EMERGENCY_BRAKING_THRESHOLD;
  }
  double x1 = length / 2;
  double y1 = width / 2;
  double x2 = -length / 2;
  double y2 = width / 2;
  double x3 = -length / 2;
  double y3 = -width / 2;
  double x4 = length / 2;
  double y4 = -width / 2;

  point_2d p1;
  uint32_t p1_cell_x, p1_cell_y;
  convert_coordinate_from_base_2_map(x1, y1, px, py, pth, p1);
  dwa_util_->get_cost_map()->get_cell_index(p1.x, p1.y, p1_cell_x, p1_cell_y);
  point_2d p2;
  uint32_t p2_cell_x, p2_cell_y;
  convert_coordinate_from_base_2_map(x2, y2, px, py, pth, p2);
  dwa_util_->get_cost_map()->get_cell_index(p2.x, p2.y, p2_cell_x, p2_cell_y);
  point_2d p3;
  uint32_t p3_cell_x, p3_cell_y;
  convert_coordinate_from_base_2_map(x3, y3, px, py, pth, p3);
  dwa_util_->get_cost_map()->get_cell_index(p3.x, p3.y, p3_cell_x, p3_cell_y);
  point_2d p4;
  uint32_t p4_cell_x, p4_cell_y;
  convert_coordinate_from_base_2_map(x4, y4, px, py, pth, p4);
  dwa_util_->get_cost_map()->get_cell_index(p4.x, p4.y, p4_cell_x, p4_cell_y);

  double circle_center_x = (p1.x + p3.x) / 2;
  double circle_center_y = (p1.y + p3.y) / 2;
  uint32_t center_cell_x, center_cell_y;
  dwa_util_->get_cost_map()->get_cell_index(circle_center_x, circle_center_y,
                                            center_cell_x, center_cell_y);

  uint32_t max_x = find_max(p1_cell_x, p2_cell_x, p3_cell_x, p4_cell_x);
  uint32_t min_x = find_min(p1_cell_x, p2_cell_x, p3_cell_x, p4_cell_x);
  uint32_t max_y = find_max(p1_cell_y, p2_cell_y, p3_cell_y, p4_cell_y);
  uint32_t min_y = find_min(p1_cell_y, p2_cell_y, p3_cell_y, p4_cell_y);

  RCLCPP_DEBUG(logger_, "max_x=%u, min_x=%u, max_y=%u, min_y=%u", max_x, min_x,
               max_y, min_y);

  for (uint32_t i = min_x; i <= max_x; i++) {
    for (uint32_t j = min_y; j <= max_y; j++) {
      double cell_distance = get_cell_cost(i, j);

      RCLCPP_DEBUG(logger_, "Cell(%u, %u), dist=%lf", i, j, cell_distance);

      // if the cell is a obstacle cell or unreachable cell, it may be invalid
      if (cell_distance == grid_map.obstacle_cost()) {
        RCLCPP_DEBUG(logger_, "Cell(%u, %u) is obstacle", i, j);
        if (within_shape(i, j, center_cell_x, center_cell_y)) {
          shape_cost++;
        }
      } else if (cell_distance == grid_map.invalid_cell_cost()) {
        RCLCPP_DEBUG(logger_, "Cell(%u, %u) is unreachable", i, j);
      }
    }
  }
}

void ObstacleCostFunction::compute_max_radius() {
  double dist = hypot(BASE_SHAPE_WIDTH, BASE_SHAPE_LENGTH);
  max_radius_ = dist / 2;
  resolution_ = dwa_util_->get_cost_map()->resolution;
}

void ObstacleCostFunction::compute_max_radius(bool is_last) {
  double width, length;
  if (is_last) {
    width = BASE_SHAPE_WIDTH;
    length = BASE_SHAPE_LENGTH;
  } else {
    width = BASE_SHAPE_WIDTH + EMERGENCY_BRAKING_THRESHOLD;
    length = BASE_SHAPE_LENGTH + EMERGENCY_BRAKING_THRESHOLD;
  }
  double dist = hypot(width, length);
  max_radius_ = dist / 2;
}

bool ObstacleCostFunction::within_shape(uint32_t i, uint32_t j, uint32_t x,
                                        uint32_t y) {
  uint32_t delta_x, delta_y;
  if (x > i) {
    delta_x = x - i;
  } else {
    delta_x = i - x;
  }

  if (y > j) {
    delta_y = y - j;
  } else {
    delta_y = j - y;
  }

  double dist = hypot(delta_x, delta_y) * resolution_;
  if (dist < max_radius_) {
    RCLCPP_DEBUG(logger_,
                 "Cell(%u, %u) is within shape(center=%u,%u), dist(%.2f) < "
                 "readius(%.2f)",
                 i, j, x, y, dist, max_radius_);
    return true;
  }
  return false;
}

uint32_t ObstacleCostFunction::find_max(double a, double b, double c,
                                        double d) {
  uint32_t max = 0;
  if (a > max) {
    max = a;
  }
  if (b > max) {
    max = b;
  }
  if (c > max) {
    max = c;
  }
  if (d > max) {
    max = d;
  }
  return max;
}

uint32_t ObstacleCostFunction::find_min(double a, double b, double c,
                                        double d) {
  uint32_t min = UINT32_MAX;
  if (a < min) {
    min = a;
  }
  if (b < min) {
    min = b;
  }
  if (c < min) {
    min = c;
  }
  if (d < min) {
    min = d;
  }
  return min;
}
} // namespace navigation_manager
} // namespace qrb
