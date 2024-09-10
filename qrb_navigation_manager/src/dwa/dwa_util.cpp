/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "dwa_util.hpp"

namespace qrb {
namespace navigation_manager {

DWAUtil::DWAUtil() {
  limits_ = LocalPathPlannerLimits();
  velocity_x_sample_number_ =
      12; // Velocity space, number of velocity samples in the x-direction
  velocity_y_sample_number_ =
      12; // Velocity space, number of velocity samples in the y-direction
  velocity_theta_sample_number_ = 20; // The number of samples in the velocity
                                      // space and angular velocity direction
  global_path_sample_step_ = 0.05;
  sim_time_ =
      2; // Simulation duration (S). If simulation duration is used to simulate
         // trajectories, if the speed extracted from the velocity space is very
         // small and the trajectory is very short,
  // there may only be one sampling point
  sim_sample_number_ =
      20; // Number of sampling points for simulating trajectory
  sim_dist_granularity_ =
      0.1; // The straight-line distance between sampling points, in meters
  sim_angle_granularity_ =
      1;             // Angle difference between sampling points, in degrees
  sim_distance_ = 1; // The distance between the starting and ending points of
                     // the simulated trajectory, in meters
}

DWAUtil::~DWAUtil() {}

LocalPathPlannerLimits DWAUtil::get_current_limits() { return limits_; }

void DWAUtil::get_simulation_config(double &sim_time,
                                    double &sim_dist_granularity,
                                    double &sim_angle_granularity,
                                    uint32_t &sim_sample_number,
                                    double &sim_distance,
                                    Eigen::Vector3f &vsamples) {
  sim_time = sim_time_;
  sim_dist_granularity = sim_dist_granularity_;
  sim_angle_granularity = sim_angle_granularity_;
  sim_sample_number = sim_sample_number_;
  sim_distance = sim_distance_;
  get_velocity_sample_number(vsamples);
}

void DWAUtil::get_global_path_sample_config(double &global_path_sample_step) {
  global_path_sample_step = global_path_sample_step_;
}

void DWAUtil::get_velocity_sample_number(Eigen::Vector3f &vsamples) {
  uint32_t vx_samp, vy_samp, vth_samp;
  vx_samp = velocity_x_sample_number_;
  vy_samp = velocity_y_sample_number_;
  vth_samp = velocity_theta_sample_number_;

  RCLCPP_DEBUG(logger_, "vx_samp=%u, vy_samp=%u, vth_samp=%u,", vx_samp,
               vy_samp, vth_samp);

  if (vx_samp <= 0) {
    RCLCPP_DEBUG(logger_, "set vx_samples to 50 instead");
    vx_samp = 50;
  }

  if (vy_samp <= 0) {
    RCLCPP_DEBUG(logger_, "set vy_samples to 50 instead");
    vy_samp = 50;
  }

  if (vth_samp <= 0) {
    RCLCPP_DEBUG(logger_, "set vth_samples to 50 instead");
    vth_samp = 50;
  }

  vsamples[0] = vx_samp;
  vsamples[1] = vy_samp;
  vsamples[2] = vth_samp;
}

std::shared_ptr<BinaryCostMap> DWAUtil::get_cost_map() { return costmap_; }

void DWAUtil::set_cost_map(std::shared_ptr<BinaryCostMap> costmap) {
  costmap_ = costmap;
}

} // namespace navigation_manager
} // namespace qrb
