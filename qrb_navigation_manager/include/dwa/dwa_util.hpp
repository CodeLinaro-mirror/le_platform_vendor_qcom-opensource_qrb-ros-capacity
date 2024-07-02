/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_DWA_UTIL_HPP_
#define NAVIGATION_MANAGER_DWA_UTIL_HPP_

#include <Eigen/Core>

#include "binary_cost_map.hpp"
#include "common/common.hpp"
#include "local_path_planner_limits.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qrb
{
namespace navigation_manager
{

/**
 * @enum navigation_manager::CostFunction
 * @desc Enum class describes index of the cost function.
 */
enum class CostFunction
{
  OSCILLATION = 1,  // OscillationCostFunction
  OBSTACLE = 2,     // ObstacleCostFunction
  PATH = 3,         // PathCostFunction
  GOAL = 4,         // GoalCostFunction
  GOAL_FRONT = 5,   // GoalFrontCostFunction
  ALIGNMENT = 6,    // AlignmentCostFunction
  TWIRLING = 7,     // TwirlingCostFunction
};

// Local window in 2d map
typedef struct
{
  double point1_x;
  double point1_y;
  double point2_x;
  double point2_y;
  double point3_x;
  double point3_y;
  double point4_x;
  double point4_y;
} local_window;

// Global navigation path in 2d map
typedef struct
{
  double circle_center_x;  // The x-coordinate of the center point of a circle
  double circle_center_y;  // The y-coordinate of the center point of a circle
  double circle_radius;    // Radius of circle
  double start_x;          // The x-coordinate of the starting point of the arc
  double start_y;          // The y-coordinate of the starting point of the arc
  double end_x;            // The x-coordinate of the end point of the arc
  double end_y;            // The y-coordinate of the end point of the arc
} nav_2d_path_t;

/**
 * @class navigation_manager::DWAUtil
 * @desc Helper class implementing local planner
 * data
 */
class DWAUtil
{
public:
  /**
   * @desc A constructor for navigation_manager::DWAUtil
   */
  DWAUtil();

  /**
   * @desc A destructor for navigation_manager::DWAUtil class
   */
  ~DWAUtil();

  /**
   * @desc Get the limitation pararmeters of robot
   */
  LocalPathPlannerLimits get_current_limits();

  /**
   * @desc Get the simulation parameters by user set
   * @param sim_time simulation duration
   * @param sim_dist_granularity Interval between simulated points
   * @param sim_angle_granularity Angular spacing between simulated points
   * @param vsamples The velocity sample parameters
   */
  void get_simulation_config(
                             double& sim_time,
                             double& sim_dist_granularity,
                             double& sim_angle_granularity,
                             uint32_t& sim_sample_number,
                             double& sim_distance,
                             Eigen::Vector3f& vsamples);

  /**
   * @desc Get the sample config for sampling global path
   * @param global_path_sample_step the sample step for golbal path
   */
  void get_global_path_sample_config(double& global_path_sample_step);

  /**
   * @desc Get the cost map
   */
  std::shared_ptr<BinaryCostMap> get_cost_map();

  /**
   * @desc Set the cost map
   * @param costmap the binary map
   */
  void set_cost_map(std::shared_ptr<BinaryCostMap> costmap);

private:
  /**
   * @desc Get velocity sample parameters
   * @param vsamples The velocity sample parameters
   */
  void get_velocity_sample_number(Eigen::Vector3f& vsamples);

  LocalPathPlannerLimits limits_;
  double sim_time_;
  double sim_dist_granularity_;
  double sim_angle_granularity_;
  double sim_distance_;
  uint32_t sim_sample_number_;
  uint32_t velocity_x_sample_number_;
  uint32_t velocity_y_sample_number_;
  uint32_t velocity_theta_sample_number_;
  double global_path_sample_step_;

  std::shared_ptr<BinaryCostMap> costmap_;

  rclcpp::Logger logger_{ rclcpp::get_logger("dwa_util") };
};
}  // namespace navigation_manager
}  // namespace qrb
#endif  // NAVIGATION_MANAGER_DWA_UTIL_HPP_
