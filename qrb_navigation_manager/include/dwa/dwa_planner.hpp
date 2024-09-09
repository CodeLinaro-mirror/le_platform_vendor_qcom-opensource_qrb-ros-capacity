/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_DWA_PLANNER_HPP_
#define NAVIGATION_MANAGER_DWA_PLANNER_HPP_

#include <Eigen/Core>
#include <vector>
#include <mutex>

#include "alignment_cost_function.hpp"
#include "binary_cost_map.hpp"
#include "dwa_util.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "goal_cost_function.hpp"
#include "goal_front_cost_function.hpp"
#include "obstacle_cost_function.hpp"
#include "oscillation_cost_function.hpp"
#include "path_cost_function.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory.hpp"
#include "trajectory_drawer.hpp"
#include "trajectory_generator.hpp"
#include "trajectory_scorer.hpp"
#include "twirling_cost_function.hpp"

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::DWAPlanner
 * @desc Implement a local planner using the Dynamic Window Approach
 * data
 */
class DWAPlanner {
public:
  /**
   * @desc A constructor for navigation_manager::DWAPlanner
   */
  explicit DWAPlanner(DWAUtil *dwa_util);

  DWAPlanner();

  /**
   * @desc A destructor for navigation_manager::DWAPlanner class
   */
  ~DWAPlanner();

  /**
   * @desc Update the cost functions before planning
   * @param current_point The current position of AMR
   * @param global_path The new global plan path
   */
  bool update_plan_and_local_costs(point_2d current_point,
                                   std::vector<nav_2d_path_t> &global_path);

  /**
   * @desc Update the cost functions before planning
   * @param current_point The current position of AMR
   * @param global_path The sample point from new global plan path
   */
  bool update_plan_and_local_costs(point_2d current_point,
                                   std::vector<point_2d> &cost_map_global_path);

  /**
   * @desc Configures the trajectory planner
   */
  void initialize(std::shared_ptr<BinaryCostMap> costmap);

  /**
   * @desc Find a good trajectory with the current state of robot
   * @param current_point The current position of robot
   * @param robot_vel The current velocity of robot
   * @param twist The velocities to send to the robot
   */
  Trajectory find_best_path(point_2d current_point,
                            const Eigen::Vector3f robot_vel,
                            geometry_msgs::msg::Twist &twist, bool is_last);

private:
  /**
   * @desc Set the velocity from the best trajectory
   */
  void set_twist(Trajectory &traj, geometry_msgs::msg::Twist &twist);

  /**
   * @desc Get the path of the global path in the cost map window
   * @param current_point The current position of robot
   * @param global_path The global plan path
   * @param local_cost_map The local cost map
   * @param local_path The local path
   */
  void get_local_plan_path(point_2d current_point,
                           std::vector<point_2d> &local_cost_map_global_path,
                           std::shared_ptr<BinaryCostMap> local_cost_map,
                           std::vector<point_2d> &local_path);

  /**
   * @desc Delete a passed waypoint
   * find the waypoint on the local plan path closest to the robot, delete the
   * points after it
   * @param current_point The current position of robot
   * @param local_path The local path
   */
  void prune_local_plan_path(point_2d current_point,
                             std::vector<point_2d> &local_path);

  /**
   * @desc Sample from global path
   * @param global_path The sample point from new global plan path
   * @param sample_step The distance of sampling
   * @param sample Store sample points
   */
  void generate_global_path_sample(std::vector<nav_2d_path_t> &global_path,
                                   double sample_step,
                                   std::vector<point_2d> &sample);

  /**
   * @desc Sample from linear global path
   * @param path The sample path
   * @param sample_step The distance of sampling
   * @param sample Store sample points
   */
  void sample_line(nav_2d_path_t path, double sample_step,
                   std::vector<point_2d> &sample);

  /**
   * @desc Sample from arc global path
   * @param path The sample path
   * @param sample_step The distance of sampling
   * @param sample Store sample points
   */
  void sample_arc(nav_2d_path_t path, double sample_step,
                  std::vector<point_2d> &sample);

  /**
   * @desc Check the point outside the window
   * @param window The window of local cost map
   * @param px The current x position of robot
   * @param py The current y position of robot
   */
  bool out_of_local_window(local_window window, double px, double py);

  void print_binary_map();

  rclcpp::Logger logger_{rclcpp::get_logger("dwa_planner")};
  DWAUtil *dwa_util_;
  TrajectoryGenerator generator_;
  TrajectoryScorer scorers_;
  Trajectory best_trajectory_;
  TwirlingCostFunction twirling_costs_;
  OscillationCostFunction oscillation_costs_;
  ObstacleCostFunction obstacle_costs_;
  PathCostFunction path_costs_;
  GoalCostFunction goal_costs_;
  GoalFrontCostFunction goal_front_costs_;
  AlignmentCostFunction alignment_costs_;

  std::vector<point_2d> local_path_;
  LocalPathPlannerLimits limits_;

  bool enable_trajectory_drawer_;
  TrajectoryDrawer drawer_;
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_DWA_PLANNER_HPP_
