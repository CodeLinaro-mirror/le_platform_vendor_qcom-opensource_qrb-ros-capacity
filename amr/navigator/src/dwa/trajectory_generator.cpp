/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_generator.hpp"

#include "velocity_space_iterator.hpp"

namespace navigator
{
TrajectoryGenerator::TrajectoryGenerator() : next_sample_index_(0)
{
}

TrajectoryGenerator::~TrajectoryGenerator()
{
}

LocalPathPlannerLimits* TrajectoryGenerator::get_limits()
{
  return limits_;
}

void TrajectoryGenerator::set_parameters(double& sim_time,
                                         double& sim_dist_granularity,
                                         double& sim_angle_granularity,
                                         uint32_t& sim_sample_number,
                                         double& sim_distance,
                                         LocalPathPlannerLimits* limits)
{
}

void TrajectoryGenerator::initialize(const point_2d& current_point,
                                     const Eigen::Vector3f& rebot_vel,
                                     std::vector<point_2d>& local_plan_path)
{
}

void TrajectoryGenerator::compute_sample_space()
{
}

bool TrajectoryGenerator::has_more_trajectories()
{
  return next_sample_index_ < velocity_sample_params_.size();
}

bool TrajectoryGenerator::generate_next_trajectory(Trajectory& traj)
{
  bool result = false;
  return result;
}

bool TrajectoryGenerator::generate_trajectory(point_2d current_point,
                                              Trajectory& traj)
{
  return true;  // trajectory has at least one point
}

point_2d TrajectoryGenerator::compute_next_point()
{
  point_2d new_point;
  return new_point;
}

void TrajectoryGenerator::print_trajectory(Trajectory& traj)
{
}
}  // namespace navigator