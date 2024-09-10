/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_TRAJECTORY_GENERATOR_HPP_
#define NAVIGATION_MANAGER_TRAJECTORY_GENERATOR_HPP_

#include <Eigen/Core>
#include <vector>

#include "dwa_util.hpp"
#include "local_path_planner_limits.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory.hpp"

using namespace std;

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::TrajectoryGenerator
 * @desc Generates trajectories based on equi-distance
 * data
 */
class TrajectoryGenerator {
public:
  /**
   * @desc A constructor for navigation_manager::TrajectoryGenerator
   */
  explicit TrajectoryGenerator();

  /**
   * @desc A destructor for navigation_manager::TrajectoryGenerator class
   */
  ~TrajectoryGenerator();

  LocalPathPlannerLimits *get_limits();

  /**
   * @desc Set parameters
   * @param sim_time simulation duration
   * @param sim_granularity Interval between simulated points
   * @param angular_sim_granularity Angular spacing between simulated points
   * @param vsamples The velocity sample parameters
   * @param limits The limitation hardware parameters of robot
   */
  void set_parameters(double &sim_time, double &sim_granularity,
                      double &angular_sim_granularity,
                      uint32_t &sim_sample_number, double &sim_distance,
                      const Eigen::Vector3f &vsamples,
                      LocalPathPlannerLimits *limits);

  /**
   * @desc Initialize the state of robot
   * @param current_point The current position of robot
   * @param rebot_vel The current velocity of robot
   * @param local_plan_path The local plan path
   */
  void initialize(const point_2d &current_point,
                  const Eigen::Vector3f &rebot_vel,
                  std::vector<point_2d> &local_plan_path, bool is_last);

  /**
   * @desc Whether the trajectory generator can create more trajectories
   */
  bool has_more_trajectories();

  /**
   * @desc Create and return the next sample trajectory
   * @param trajectory The simulation trajectory
   */
  bool generate_next_trajectory(Trajectory &traj);

private:
  /**
   * @desc Compute the velocity space sample
   */
  void compute_sample_space(bool is_last);

  /**
   * @desc Compute the next point of simulation trajectory
   * @param current_point The current position of robot
   * @param velocity The velocity from sample space
   * @param dt The duration of simulation
   */
  point_2d compute_next_point(point_2d &current_point,
                              const Eigen::Vector3f &velocity, double dt);

  /**
   * @desc Create an simulation trajectory
   * @param current_point The current position of robot
   * @param sample_target_velocity The velocity from sample space
   * @param traj The simulation trajectory
   */
  bool generate_trajectory(point_2d current_point,
                           Eigen::Vector3f sample_target_velocity,
                           Trajectory &traj);

  void print_trajectory(Trajectory &traj);
  void debug_assert();

  double simulation_time_;
  double simulation_dist_granularity_;
  double simulation_angle_granularity_;
  uint32_t simulation_sample_number_;
  double simulation_distance_;
  LocalPathPlannerLimits *limits_;
  Eigen::Vector3f vsamples_;

  // to store velocity sample params of each sample
  std::vector<Eigen::Vector3f> velocity_sample_params_;
  Eigen::Vector3f current_velocity_;
  point_2d current_point_;

  uint32_t next_sample_index_;

  std::vector<point_2d> local_plan_path_;

  rclcpp::Logger logger_{rclcpp::get_logger("trajectory_generator")};
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_TRAJECTORY_GENERATOR_HPP_
