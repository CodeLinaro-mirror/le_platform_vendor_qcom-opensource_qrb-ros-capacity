/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_TRAJECTORY_SCORER_HPP_
#define NAVIGATION_MANAGER_TRAJECTORY_SCORER_HPP_

#include <stdint.h>

#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "trajectory.hpp"
#include "trajectory_cost_function.hpp"
#include "trajectory_generator.hpp"

using namespace std;

#define DEBUG_TRAJECTORY false

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::TrajectoryScorer
 * @desc Score the simulation trajectory
 * data
 */
class TrajectoryScorer {
public:
  /**
   * @desc A constructor for navigation_manager::TrajectoryScorer
   */
  TrajectoryScorer();

  TrajectoryScorer(TrajectoryGenerator *generator,
                   std::vector<TrajectoryCostFunction *> &scorers,
                   DWAUtil *dwa_util);

  /**
   * @desc A destructor for navigation_manager::TrajectoryScorer class
   */
  ~TrajectoryScorer();

  /**
   * @desc fint the best trajectory of simulation trajectories
   * This trajectory has the lowest score
   * @param traj The best trajectory
   * @param all_explored  NULL or a container to collect all trajectories
   */
  bool find_best_trajectory(const Eigen::Vector3f &rebot_vel, Trajectory &traj,
                            std::vector<Trajectory> *all_explored,
                            bool is_last);

private:
  /**
   * @desc score a trajectory
   * @param traj one trajectory of simulation trajectories
   * @param traj The socre of trajectory
   */
  double score_trajectory(Trajectory &loop_traj, double &loop_traj_cost,
                          bool is_last);

  void get_best_trajectory(const Eigen::Vector3f &rebot_vel, Trajectory &traj,
                           std::vector<Trajectory> &trajs);

  /**
   * @desc Convert the cost function to string
   * @param id The id of cost function
   */
  std::string function_id_to_string(uint8_t id);

  void print_best_trajectory(Trajectory &traj);
  void find_best_trajectory_again(vector<Trajectory> &all_explored,
                                  Trajectory &best);
  void copy_trajectory(Trajectory &src, Trajectory &dest);
  void print_cost(vector<Trajectory> &all_explored);

  TrajectoryGenerator *generator_;
  std::vector<TrajectoryCostFunction *> scorers_;
  DWAUtil *dwa_util_;
  uint32_t traj_id_;

  rclcpp::Logger logger_{rclcpp::get_logger("trajectory_scorer")};
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_TRAJECTORY_SCORER_HPP_
