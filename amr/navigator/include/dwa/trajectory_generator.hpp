/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_TRAJECTORY_GENERATOR_HPP_
#define NAVIGATOR_TRAJECTORY_GENERATOR_HPP_

#include <vector>

#include "dwa_util.hpp"
#include "local_path_planner_limits.hpp"

#include "trajectory.hpp"

using namespace std;

namespace navigator
{
/**
 * @class navigator::TrajectoryGenerator
 * @desc Generates trajectories based on equi-distance
 * data
 */
class TrajectoryGenerator
{
public:
  /**
   * @desc A constructor for navigator::TrajectoryGenerator
   */
  explicit TrajectoryGenerator();

  /**
   * @desc A destructor for navigator::TrajectoryGenerator class
   */
  ~TrajectoryGenerator();

  LocalPathPlannerLimits* get_limits();

  /**
   * @desc Set parameters
   * @param sim_time simulation duration
   * @param sim_granularity Interval between simulated points
   * @param angular_sim_granularity Angular spacing between simulated points
   * @param vsamples The velocity sample parameters
   * @param limits The limitation hardware parameters of robot
   */
  void set_parameters(double& sim_time,
                      double& sim_granularity,
                      double& angular_sim_granularity,
                      uint32_t& sim_sample_number,
                      double& sim_distance,
                      LocalPathPlannerLimits* limits);

  /**
   * @desc Initialize the state of robot
   * @param current_point The current position of robot
   * @param rebot_vel The current velocity of robot
   * @param local_plan_path The local plan path
   */
  void initialize();

  /**
   * @desc Whether the trajectory generator can create more trajectories
   */
  bool has_more_trajectories();

  /**
   * @desc Create and return the next sample trajectory
   * @param trajectory The simulation trajectory
   */
  bool generate_next_trajectory(Trajectory& traj);

private:
  /**
   * @desc Compute the velocity space sample
   */
  void compute_sample_space();

  /**
   * @desc Compute the next point of simulation trajectory
   * @param current_point The current position of robot
   * @param velocity The velocity from sample space
   * @param dt The duration of simulation
   */
  point_2d compute_next_point();

  /**
   * @desc Create an simulation trajectory
   * @param current_point The current position of robot
   * @param sample_target_velocity The velocity from sample space
   * @param traj The simulation trajectory
   */
  bool generate_trajectory();

  void print_trajectory(Trajectory& traj);
  void debug_assert();

  double simulation_time_;
  double simulation_dist_granularity_;
  double simulation_angle_granularity_;
  uint32_t simulation_sample_number_;
  double simulation_distance_;
  LocalPathPlannerLimits* limits_;

  // to store velocity sample params of each sample
  point_2d current_point_;

  uint32_t next_sample_index_;

  std::vector<point_2d> local_plan_path_;

};
}  // namespace navigator
#endif  // NAVIGATOR_TRAJECTORY_GENERATOR_HPP_
