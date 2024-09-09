/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_TRAJECTORY_COST_FUNCTION_HPP_
#define NAVIGATION_MANAGER_TRAJECTORY_COST_FUNCTION_HPP_

#include "trajectory.hpp"
#include <string>

using namespace std;

namespace qrb {
namespace navigation_manager {

/**
 * @enum navigation_manager::Invalid_Trajectory
 * @desc Enum class representing the reason of invalid trajectory.
 */
enum class Invalid_Trajectory {
  OSCILLATION = -5, // trajectory is oscillation
  OUT_OF_MAP = -4,  // trajectory is out of the map
  OBSTACLE = -3,    // there are obstacles on the trajectory
  UNREACHABLE = -2, // trajectory is unreachable
  UNKNOWN = -1,     // trajectory is unknown
};

/**
 * @class navigation_manager::TrajectoryCostFunction
 * @desc Provides an interface for scoring trajectories
 * data
 */
class TrajectoryCostFunction {
public:
  /**
   * @desc A constructor for navigation_manager::TrajectoryCostFunction
   */
  TrajectoryCostFunction();

  /**
   * @desc A destructor for navigation_manager::TrajectoryCostFunction class
   */
  ~TrajectoryCostFunction();

  /**
   * @desc Compute the distances between cells on gird map
   * Subclasses may overwrite. Return false in case there is any error.
   */
  virtual bool prepare() = 0;

  /**
   * @desc Return a score of trajectory
   * @param trajectory Simulation trajectory from velocity space samples
   */
  virtual double score_trajectory(Trajectory &trajectory, bool is_last) = 0;

  /**
   * @desc Get the scale of cost function
   */
  double get_scale();

  /**
   * @desc Set the scale of cost function
   * @param scale The cost ratio
   */
  void set_scale(double scale);

  std::string get_function_name();

  void set_function_name(std::string name);

private:
  double scale_;
  std::string name_;
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_TRAJECTORY_COST_FUNCTION_HPP_
