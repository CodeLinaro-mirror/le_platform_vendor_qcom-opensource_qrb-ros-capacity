/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "dwa_planner.hpp"

#include "local_path_planner_limits.hpp"
#include "trajectory_scorer.hpp"

namespace qrb {
namespace navigation_manager {

DWAPlanner::DWAPlanner(DWAUtil *dwa_util)
    : dwa_util_(dwa_util), obstacle_costs_(dwa_util), path_costs_(dwa_util),
      goal_costs_(dwa_util), goal_front_costs_(dwa_util),
      alignment_costs_(dwa_util) {
  // Add all cost functions that will be applied in order
  // Reference to navigation_manager::CostFunction
  std::vector<navigation_manager::TrajectoryCostFunction *> scorers;
  // scorers.push_back(&oscillation_costs_);  // Discard oscillating motion
  // oscillation_costs_.set_function_name("oscillation_cost_function");

  scorers.push_back(
      &obstacle_costs_); // Discard trajectory that moves into obstacles
  obstacle_costs_.set_function_name("obstacle_cost_function");

  scorers.push_back(
      &path_costs_); // Priority trajectory approaching global plan path
  path_costs_.set_function_name("path_cost_function");

  // path_costs_.set_scale(0.3);
  scorers.push_back(
      &goal_costs_); // Priority trajectory that towards the goal of local path
  goal_costs_.set_function_name("goal_cost_function");

  scorers.push_back(
      &goal_front_costs_); // Priority trajectory that makes the direction
                           // towards the goal of local path
  goal_front_costs_.set_function_name("goal_front_cost_function");

  scorers.push_back(&alignment_costs_); // Priority trajectory approaching
                                        // global planning path
  alignment_costs_.set_function_name("alignment_cost_function");

  scorers.push_back(&twirling_costs_); // Priority linear trajectory
  twirling_costs_.set_function_name("twirling_cost_function");

  scorers_ =
      navigation_manager::TrajectoryScorer(&generator_, scorers, dwa_util_);

  enable_trajectory_drawer_ = false;
}

DWAPlanner::DWAPlanner() {}

DWAPlanner::~DWAPlanner() {}

bool DWAPlanner::update_plan_and_local_costs(
    point_2d current_point, std::vector<nav_2d_path_t> &global_path) {
  double global_path_sample_step;
  dwa_util_->get_global_path_sample_config(global_path_sample_step);
  std::vector<point_2d> global_path_sample;
  generate_global_path_sample(global_path, global_path_sample_step,
                              global_path_sample);
  get_local_plan_path(current_point, global_path_sample,
                      dwa_util_->get_cost_map(), local_path_);
  uint32_t len = local_path_.size();
  if (len == 0) {
    RCLCPP_ERROR(logger_,
                 "Update local path failed because local path size is 0");
    return false;
  }
  prune_local_plan_path(current_point, local_path_);
  obstacle_costs_.set_target_points(local_path_);
  path_costs_.set_target_points(local_path_);
  goal_costs_.set_target_points(local_path_);
  goal_front_costs_.set_target_points(local_path_);
  alignment_costs_.set_target_points(local_path_);
  return true;
}

bool DWAPlanner::update_plan_and_local_costs(
    point_2d current_point, std::vector<point_2d> &cost_map_global_path) {
  double global_path_sample_step;
  dwa_util_->get_global_path_sample_config(global_path_sample_step);
  RCLCPP_DEBUG(logger_, "global_path_sample_step:%f", global_path_sample_step);
  get_local_plan_path(current_point, cost_map_global_path,
                      dwa_util_->get_cost_map(), local_path_);
  uint32_t len = local_path_.size();
  if (len == 0) {
    RCLCPP_ERROR(logger_,
                 "Update local path failed because local path size is 0");
    return false;
  }
  prune_local_plan_path(current_point, local_path_);
  obstacle_costs_.set_target_points(local_path_);
  path_costs_.set_target_points(local_path_);
  goal_costs_.set_target_points(local_path_);
  goal_front_costs_.set_target_points(local_path_);
  alignment_costs_.set_target_points(local_path_);
  return true;
}

void DWAPlanner::initialize(std::shared_ptr<BinaryCostMap> costmap) {
  limits_ = dwa_util_->get_current_limits();
  double sim_time;
  double sim_dist_granularity;
  double sim_angle_granularity;
  uint32_t sim_sample_number;
  double sim_distance;
  Eigen::Vector3f vsamples;

  dwa_util_->get_simulation_config(sim_time, sim_dist_granularity,
                                   sim_angle_granularity, sim_sample_number,
                                   sim_distance, vsamples);
  generator_.set_parameters(sim_time, sim_dist_granularity,
                            sim_angle_granularity, sim_sample_number,
                            sim_distance, vsamples, &limits_);
}

Trajectory DWAPlanner::find_best_path(point_2d current_point,
                                      const Eigen::Vector3f robot_vel,
                                      geometry_msgs::msg::Twist &twist,
                                      bool is_last) {
  RCLCPP_DEBUG(logger_,
               "Compute the velocity space before finding the best path");
  generator_.initialize(current_point, robot_vel, local_path_, is_last);

  // find best trajectory by scoring the samples
  best_trajectory_.set_cost(-7);
  std::vector<Trajectory> all_explored;
  bool result;
  RCLCPP_DEBUG(logger_, "Start finding the best path");

  result = scorers_.find_best_trajectory(robot_vel, best_trajectory_,
                                         &all_explored, is_last);
  if (result) {
    RCLCPP_DEBUG(logger_, "Find the best trajectory");
  } else {
    RCLCPP_ERROR(logger_, "No best trajectory found");
  }

  // debrief stateful scoring functions
  double min_velocity_trans;
  min_velocity_trans = dwa_util_->get_current_limits().min_velocity_trans;
  oscillation_costs_.update_oscillation_flags(current_point, &best_trajectory_,
                                              min_velocity_trans);
  set_twist(best_trajectory_, twist);
  if (enable_trajectory_drawer_) {
    drawer_.draw_trajectories(local_path_, best_trajectory_, all_explored);
  }

  return best_trajectory_;
}

void DWAPlanner::set_twist(Trajectory &traj, geometry_msgs::msg::Twist &twist) {
  // if there is not a legal trajectory, send zero command
  if (traj.get_cost() < 0) {
    twist.linear.x = 0;
    twist.linear.y = 0;
    twist.linear.z = 0;
    twist.angular.x = 0;
    twist.angular.y = 0;
    twist.angular.z = 0;
  } else {
    twist.linear.x = traj.get_x_velocity();
    twist.linear.y = traj.get_y_velocity();
    twist.angular.z = traj.get_angular_velocity();
  }
}

void DWAPlanner::get_local_plan_path(
    point_2d current_point, std::vector<point_2d> &local_cost_map_global_path,
    std::shared_ptr<BinaryCostMap> local_cost_map,
    std::vector<point_2d> &local_path) {
  if (local_cost_map == nullptr) {
    RCLCPP_ERROR(logger_, "local cost map is NULL");
    return;
  }
  uint32_t cell_count_x = local_cost_map->width;
  uint32_t cell_count_y = local_cost_map->height;
  double resolution = local_cost_map->resolution;
  double window_width = cell_count_x * resolution;
  double window_height = cell_count_y * resolution;
  // window center shoulb be the current point in local cost map, not world map
  // current point is the position in local cost map
  double window_center_x = current_point.x;
  double window_center_y = current_point.y;

  local_window window;
  window.point1_x = window_center_x - window_width / 2;
  window.point1_y = window_center_y - window_height / 2;
  window.point2_x = window_center_x + window_width / 2;
  window.point2_y = window.point1_y;
  window.point3_x = window_center_x + window_width / 2;
  window.point3_y = window_center_y + window_height / 2;
  window.point4_x = window.point1_x;
  window.point4_y = window.point3_y;

  // local_cost_map_global_path is global path in local cost map
  uint32_t global_path_size = local_cost_map_global_path.size();
  if (global_path_size == 0) {
    RCLCPP_ERROR(logger_, "no global path");
    return;
  }
  RCLCPP_DEBUG(
      logger_,
      "global_path_size:%d, cell_count_x=%d, cell_count_y=%d, resolution=%lf,"
      "window_center(%.2f, %.2f), "
      "window(%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f)",
      global_path_size, cell_count_x, cell_count_y, resolution, window_center_x,
      window_center_y, window.point1_x, window.point1_y, window.point2_x,
      window.point2_y, window.point3_x, window.point3_y, window.point4_x,
      window.point4_y);

  double global_path_p1_x = local_cost_map_global_path[0].x;
  double global_path_p1_y = local_cost_map_global_path[0].y;
  RCLCPP_DEBUG(logger_, "g_p1_x=%lf, g_p1_x=%lf", global_path_p1_x,
               global_path_p1_y);
  // reset the local path before updating
  local_path.clear();

  std::string path_out_of_window_str;
  std::string local_path_str;
  for (uint32_t i = 0; i < global_path_size; i++) {
    double point_x = local_cost_map_global_path[i].x;
    double point_y = local_cost_map_global_path[i].y;
    double point_angle = local_cost_map_global_path[i].angle;

    if (out_of_local_window(window, point_x, point_y)) {
      path_out_of_window_str += std::to_string(point_x) + ",";
      path_out_of_window_str += std::to_string(point_y) + ",";
    } else {
      point_2d local_point;
      local_point.x = point_x;
      local_point.y = point_y;
      local_point.angle = point_angle;
      local_path.push_back(local_point);

      local_path_str += std::to_string(point_x) + ",";
      local_path_str += std::to_string(point_y) + ",";
    }
  }
  RCLCPP_DEBUG(logger_, "Local path: %s, size :%ld", local_path_str.c_str(),
               local_path.size());
  RCLCPP_DEBUG(logger_, "Path out of window: %s, size :%ld",
               path_out_of_window_str.c_str(),
               global_path_size - local_path.size());
}

void DWAPlanner::prune_local_plan_path(point_2d current_point,
                                       std::vector<point_2d> &local_path) {
  uint32_t local_path_size = local_path.size();

  if (local_path_size == 0) {
    RCLCPP_ERROR(logger_, "no local path");
    return;
  }

  double current_point_x = current_point.x;
  double current_point_y = current_point.y;
  double distance_sq = 0;
  double shortest_distance_sq = 0;
  uint32_t shortest_distance_index = 0;

  for (uint32_t i = 0; i < local_path_size; i++) {
    double point_x = local_path[i].x;
    double point_y = local_path[i].y;
    double dist_x = current_point_x - point_x;
    double dist_y = current_point_y - point_y;
    distance_sq = dist_x * dist_x + dist_y * dist_y;
    if (shortest_distance_sq == 0) {
      shortest_distance_sq = distance_sq;
      shortest_distance_index = i;
    } else if (distance_sq <= shortest_distance_sq) {
      shortest_distance_sq = distance_sq;
      shortest_distance_index = i;
    }
  }

  if (shortest_distance_index == 0) {
    RCLCPP_WARN(logger_, "No point on the local path has been passed");
    return;
  }

  for (uint32_t i = 0; i < shortest_distance_index; i++) {
    local_path.erase(local_path.begin());
  }

  RCLCPP_DEBUG(
      logger_,
      "Delete %d waypoints from local path(%d), the prune path size is %ld",
      shortest_distance_index, local_path_size, local_path.size());
}

void DWAPlanner::generate_global_path_sample(
    std::vector<nav_2d_path_t> &global_path, double sample_step,
    std::vector<point_2d> &sample) {
  uint32_t path_size;
  path_size = global_path.size();

  if (path_size == 0) {
    RCLCPP_ERROR(logger_, "no global path to sample");
    return;
  }

  nav_2d_path_t path;
  for (uint32_t i = 0; i < path_size; i++) {
    path = global_path[0];
    double r = path.circle_radius;
    if (r == 0) {
      sample_line(path, sample_step, sample);
    } else if (r > 0) {
      // sample_arc(path, sample_step, sample);
    } else {
      RCLCPP_ERROR(logger_, "global_path is invalid");
    }
  }
}

void DWAPlanner::sample_line(nav_2d_path_t path, double sample_step,
                             std::vector<point_2d> &sample) {
  double line_start_x = path.start_x;
  double line_start_y = path.start_y;
  double line_end_x = path.end_x;
  double line_end_y = path.end_y;
  double sqdist = (line_end_x - line_start_x) * (line_end_x - line_start_x) +
                  (line_end_y - line_start_y) * (line_end_y - line_start_y);

  point_2d start_point;
  double line_angle =
      atan2(line_end_y - line_start_y, line_end_x - line_start_x);
  start_point.x = line_start_x;
  start_point.y = line_start_y;
  start_point.angle = line_angle;
  sample.push_back(start_point);

  double deltax = sample_step * cos(line_angle);
  double deltay = sample_step * sin(line_angle);

  uint32_t steps = ceil((sqrt(sqdist)) / sample_step);
  for (uint32_t j = 1; j < steps; ++j) {
    point_2d next_point;
    next_point.x = line_start_x + j * deltax;
    next_point.y = line_start_y + j * deltay;
    next_point.angle = line_angle;
    sample.push_back(next_point);
  }
  point_2d end_point;
  end_point.x = line_end_x;
  end_point.y = line_end_y;
  end_point.angle = line_angle;
  sample.push_back(end_point);
}

// TODO:no direction
/*void DWAPlanner::sample_arc(nav_2d_path_t path, double sample_step,
std::vector<point_2d>& sample)
{
  double arc_center_x = path.circle_center_x;
  double arc_center_y = path.circle_center_y;
  double arc_radius = path.circle_radius;
  double arc_start_x = path.start_x;
  double arc_start_y = path.start_y;
  double arc_end_x = path.end_x;
  double arc_end_y = path.end_y;

  point_2d start_point;
  double arc_center_angle = atan2(arc_start_y - arc_center_y, arc_start_x -
arc_center_x); double arc_start_angle = arc_center_angle - 90;
}*/

bool DWAPlanner::out_of_local_window(local_window window, double px,
                                     double py) {
  double point1_x = window.point1_x;
  double point1_y = window.point1_y;
  double point3_x = window.point3_x;
  double point3_y = window.point3_y;

  /**
   *      4______3
   *      |      |
   *      |   P  |
   *      |______|
   *      1      2
   */
  if ((px >= point1_x) && (py >= point1_y) && (px <= point3_x) &&
      (py <= point3_y)) {
    return false;
  }
  return true;
}

void DWAPlanner::print_binary_map() {
  std::shared_ptr<BinaryCostMap> costmap = dwa_util_->get_cost_map();

  std::string costmap_str;

  for (uint32_t i = 0; i < 200; ++i) {
    costmap_str += std::to_string(costmap->data[i]) + ",";
  }
  RCLCPP_WARN(logger_, "291---binary costmap_str:%s", costmap_str.c_str());
}
} // namespace navigation_manager
} // namespace qrb
