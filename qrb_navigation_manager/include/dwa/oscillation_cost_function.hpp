/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_OSCILLATION_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_OSCILLATION_COST_FUNCTION_HPP_

#include <Eigen/Core>
#include <trajectory_cost_function.hpp>

#include "dwa_util.hpp"
#include "trajectory.hpp"

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::OscillationCostFunction
 * @desc Confirm whether there is oscillation in the trajectory
 */
class OscillationCostFunction : public TrajectoryCostFunction {
public:
  /**
   * @desc A constructor for navigation_manager::OscillationCostFunction
   */
  explicit OscillationCostFunction();

  /**
   * @desc A destructor for navigation_manager::OscillationCostFunction class
   */
  ~OscillationCostFunction();

  /**
   * @desc Score the trajectory
   * if trajectory has not oscillation, return zore
   * if trajectory has oscillation, return negative value
   * @param trajectory The trajectory
   */
  double score_trajectory(Trajectory &trajectory, bool is_last);

  bool prepare() { return true; };

  /**
   * @desc Set the distance that the oscillation flags can be reset
   * @param distance The distance that AMR moves after oscillation flags are set
   * @param angle The angle that AMR rotates after oscillation flags are set
   */
  void set_oscillation_reset_distance(double distance, double angle);

  /**
   * @desc Update the flags of oscillation
   * @param point The current position of AMR
   * @param traj The selected trajectory
   * @param min_vel_trans The min velocity of robot
   */
  void update_oscillation_flags(point_2d point, Trajectory *traj,
                                double min_vel_trans);

  /**
   * @desc If AMR moved far enough, AMR can be reset the flags
   * @param point The current position of AMR
   * @param prev_point The previous position of AMR
   */
  void reset_oscillation_flags_if_possible(const point_2d &point,
                                           const point_2d &prev_point);

  /**
   * @desc Reset the oscillation flags for the local planner
   */
  void reset_oscillation_flags();

  /**
   * @desc  Given a trajectory that's selected, set flags if needed to
   * prevent the robot from oscillating
   * @param traj The selected trajectory
   * @param min_vel_trans The min velocity of robot
   */
  bool set_oscillation_flags(Trajectory *traj, double min_vel_trans);

private:
  // this flag means that the AMR is moving forward in x direction
  bool forward_x_positive_flag_;
  // this flag means that the AMR is moving backward in x direction
  bool forward_x_negative_flag_;
  // this flag means that the AMR is forbidden from moving forward in x
  // direction otherwise it will be judged as oscillation
  bool forward_x_forbidden_flag_;
  // this flag means that the AMR can only move forward in x direction
  // otherwise it will be judged as oscillation
  bool forward_x_only_flag_;

  // this flag means that the AMR is moving forward in y direction
  bool forward_y_positive_flag_;
  // this flag means that the AMR is moving backward in y direction
  bool forward_y_negative_flag_;
  // this flag means that the AMR is forbidden from moving forward in y
  // direction otherwise it will be judged as oscillation
  bool forward_y_forbidden_flag_;
  // this flag means that the AMR can only move forward in y direction
  // otherwise it will be judged as oscillation
  bool forward_y_only_flag_;

  // this flag means that the AMR is rotating counterclockwise in angular
  // direction
  bool counterclockwise_rotaion_positive_flag_;
  // this flag means that the AMR is rotating clockwise in angular direction
  bool counterclockwise_rotaion_negative_flag_;
  // this flag means that the AMR is forbidden from rotating counterclockwise in
  // angular direction otherwise it will be judged as oscillation
  bool counterclockwise_rotaion_forbidden_flag_;
  // this flag means that the AMR can only rotate counterclockwise in angular
  // direction otherwise it will be judged as oscillation
  bool counterclockwise_rotaion_only_flag_;

  point_2d previous_point_;
  double oscillation_reset_distance_;
  double oscillation_reset_angle_;

  rclcpp::Logger logger_{rclcpp::get_logger("oscillation_cost_function")};
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_OSCILLATION_COST_FUNCTION_HPP_
