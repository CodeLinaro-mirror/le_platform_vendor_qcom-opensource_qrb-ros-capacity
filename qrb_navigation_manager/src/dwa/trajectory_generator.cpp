/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_generator.hpp"

#include "velocity_space_iterator.hpp"

namespace qrb {
namespace navigation_manager {

TrajectoryGenerator::TrajectoryGenerator() : next_sample_index_(0) {}

TrajectoryGenerator::~TrajectoryGenerator() {}

LocalPathPlannerLimits *TrajectoryGenerator::get_limits() { return limits_; }

void TrajectoryGenerator::set_parameters(double &sim_time,
                                         double &sim_dist_granularity,
                                         double &sim_angle_granularity,
                                         uint32_t &sim_sample_number,
                                         double &sim_distance,
                                         const Eigen::Vector3f &vsamples,
                                         LocalPathPlannerLimits *limits) {
  simulation_time_ = sim_time;
  simulation_dist_granularity_ = sim_dist_granularity;
  simulation_angle_granularity_ = sim_angle_granularity;
  simulation_sample_number_ = sim_sample_number;
  simulation_distance_ = sim_distance;
  vsamples_ = vsamples;
  limits_ = limits;
}

void TrajectoryGenerator::initialize(const point_2d &current_point,
                                     const Eigen::Vector3f &rebot_vel,
                                     std::vector<point_2d> &local_plan_path,
                                     bool is_last) {
  RCLCPP_DEBUG(logger_, "limits_.max_velocity_x=%f", limits_->max_velocity_x);

  current_velocity_ = rebot_vel;
  current_point_ = current_point;
  local_plan_path_ = local_plan_path;
  next_sample_index_ = 0;
  compute_sample_space(is_last);
}

void TrajectoryGenerator::compute_sample_space(bool is_last) {
  velocity_sample_params_.clear();
  double robot_max_velocity_x;
  double robot_min_velocity_x;

  if (is_last) {
    robot_max_velocity_x = limits_->max_velocity_x;
    robot_min_velocity_x = limits_->min_velocity_x;
  } else {
    robot_max_velocity_x = limits_->max_velocity_x + 0.15;
    robot_min_velocity_x = limits_->min_velocity_x + 0.15;
  }

  double robot_max_velocity_y = limits_->max_velocity_y;
  double robot_max_velocity_theta = limits_->max_velocity_theta;

  double robot_min_velocity_y = limits_->min_velocity_y;
  double robot_min_velocity_theta = limits_->min_velocity_theta;
  double acceleration_limit_x = limits_->acceleration_limit_x;
  double acceleration_limit_y = limits_->acceleration_limit_y;
  double acceleration_limit_theta = limits_->acceleration_limit_theta;

  RCLCPP_DEBUG(logger_,
               "limits,min_x=%f,max_x=%f,acc_x=%f,min_y=%f,max_y=%f,acc_y=%f,"
               "min_theta=%f,max_"
               "theta=%f,acc_theta=%f",
               robot_min_velocity_x, robot_max_velocity_x, acceleration_limit_x,
               robot_min_velocity_y, robot_max_velocity_y, acceleration_limit_y,
               robot_min_velocity_theta, robot_max_velocity_theta,
               acceleration_limit_theta);
  RCLCPP_DEBUG(logger_, "simulation_time=%f", simulation_time_);
  // only sample within velocities we reach in sim_period
  double current_velocity_x = current_velocity_[0];
  double max_moving_velocity_x =
      current_velocity_x + acceleration_limit_x * simulation_time_;
  double max_sample_velocity_x =
      std::min(robot_max_velocity_x, max_moving_velocity_x);
  RCLCPP_DEBUG(logger_, "current_velocity_x=%f, max_moving_velocity_x=%f",
               current_velocity_x, max_moving_velocity_x);

  double current_velocity_y = current_velocity_[1];
  double max_moving_velocity_y =
      current_velocity_y + acceleration_limit_y * simulation_time_;
  double max_sample_velocity_y =
      std::min(robot_max_velocity_y, max_moving_velocity_y);
  RCLCPP_DEBUG(logger_, "current_velocity_y=%f, max_moving_velocity_y=%f",
               current_velocity_y, max_moving_velocity_y);

  double current_velocity_theta = current_velocity_[2];
  double max_moving_velocity_theta =
      current_velocity_theta + acceleration_limit_theta * simulation_time_;
  double max_sample_velocity_theta =
      std::min(robot_max_velocity_theta, max_moving_velocity_theta);
  RCLCPP_DEBUG(logger_,
               "current_velocity_theta=%f, max_moving_velocity_theta=%f",
               current_velocity_theta, max_moving_velocity_theta);

  double min_moving_velocity_x =
      current_velocity_x - acceleration_limit_x * simulation_time_;
  double min_sample_velocity_x =
      std::max(robot_min_velocity_x, min_moving_velocity_x);
  RCLCPP_DEBUG(logger_, "max_moving_velocity_x=%f", max_moving_velocity_x);

  double min_moving_velocity_y =
      current_velocity_y - acceleration_limit_y * simulation_time_;
  double min_sample_velocity_y =
      std::max(robot_min_velocity_y, min_moving_velocity_y);
  RCLCPP_DEBUG(logger_, "max_moving_velocity_y=%f", max_moving_velocity_y);

  double min_moving_velocity_theta =
      current_velocity_theta - acceleration_limit_theta * simulation_time_;
  double min_sample_velocity_theta =
      std::max(robot_min_velocity_theta, min_moving_velocity_theta);
  RCLCPP_DEBUG(logger_, "max_moving_velocity_theta=%f",
               max_moving_velocity_theta);

  Eigen::Vector3f velocity_sample = Eigen::Vector3f::Zero();
  uint32_t velocity_x_sample_number = vsamples_[0];
  uint32_t velocity_y_sample_number = vsamples_[1];
  uint32_t velocity_theta_sample_number = vsamples_[2];

  RCLCPP_DEBUG(logger_,
               "sample "
               "vel,min_x=%f,max_x=%f,x_num=%u,min_y=%f,max_y=%f,y_num=%u,min_"
               "theta=%f,max_theta=%"
               "f,theta_num=%u",
               min_sample_velocity_x, max_sample_velocity_x,
               velocity_x_sample_number, min_sample_velocity_y,
               max_sample_velocity_y, velocity_y_sample_number,
               min_sample_velocity_theta, max_sample_velocity_theta,
               velocity_theta_sample_number);

  VelocitySpaceIterator vel_x_it(min_sample_velocity_x, max_sample_velocity_x,
                                 velocity_x_sample_number);
  VelocitySpaceIterator vel_y_it(min_sample_velocity_y, max_sample_velocity_y,
                                 velocity_y_sample_number);
  VelocitySpaceIterator vel_th_it(min_sample_velocity_theta,
                                  max_sample_velocity_theta,
                                  velocity_theta_sample_number);

  for (; !vel_x_it.is_finished(); vel_x_it++) {
    velocity_sample[0] = vel_x_it.get_velocity();
    for (; !vel_y_it.is_finished(); vel_y_it++) {
      velocity_sample[1] = vel_y_it.get_velocity();
      for (; !vel_th_it.is_finished(); vel_th_it++) {
        velocity_sample[2] = vel_th_it.get_velocity();
        velocity_sample_params_.push_back(velocity_sample);
      }
      vel_th_it.reset();
    }
    vel_y_it.reset();
  }
  RCLCPP_DEBUG(logger_, "Velicity space sample size :%ld",
               velocity_sample_params_.size());
}

bool TrajectoryGenerator::has_more_trajectories() {
  return next_sample_index_ < velocity_sample_params_.size();
}

bool TrajectoryGenerator::generate_next_trajectory(Trajectory &traj) {
  bool result = false;
  if (has_more_trajectories()) {
    if (generate_trajectory(current_point_,
                            velocity_sample_params_[next_sample_index_],
                            traj)) {
      result = true;
    }
  }
  next_sample_index_++;
  return result;
}

bool TrajectoryGenerator::generate_trajectory(
    point_2d current_point, Eigen::Vector3f sample_target_velocity,
    Trajectory &traj) {
  double vmag = hypot(sample_target_velocity[0], sample_target_velocity[1]);

  if (vmag == 0) {
    RCLCPP_DEBUG(logger_,
                 "Generate trajectory failed because smaple velocity is 0");
    return false;
  }

  RCLCPP_DEBUG(logger_, "vmag=%f, sam_vel_x=%f, sam_vel_y=%f", vmag,
               sample_target_velocity[0], sample_target_velocity[1]);
  traj.set_cost(-1.0);
  // reset it before trajectory is used again
  traj.reset_points();
  traj.reset_shape_points();

  // If the trajectory is simulated at the same time, the trajectory points at
  // low speeds are very small, and there are many trajectory points at high
  // speeds
  /*uint32_t number_steps;

  // compute the number of steps
  // the distance the robot would travel in simulation time if it did not change
  velocity double simulation_time_distance = vmag * simulation_time_;
  // the angle the robot would rotate in simulation time
  double simulation_time_angle = fabs(sample_target_velocity[2]) *
  simulation_time_;

  RCLCPP_INFO(logger_, "simulation_time_distance=%f,
  simulation_dist_granularity=%f", simulation_time_distance,
  simulation_dist_granularity_); RCLCPP_INFO(logger_, "simulation_time_angle=%f,
  simulation_angle_granularity=%f", simulation_time_angle,
  simulation_angle_granularity_);

  double number_steps_distance = simulation_time_distance /
  simulation_dist_granularity_; double number_steps_angle =
  simulation_time_angle / simulation_angle_granularity_; number_steps =
  ceil(std::max(number_steps_distance, number_steps_angle));

  RCLCPP_INFO(logger_, "number_steps_distance=%f, number_steps_angle=%f",
  number_steps_distance, number_steps_angle);

  if (number_steps == 0) {
    RCLCPP_ERROR(logger_, "number_steps is zero");
    return false;
  }*/

  // compute a duration between two simulation point with simulation time
  double dt = simulation_time_ / simulation_sample_number_;

  // comupte a duration between two simulation point with simulation distance
  // double sim_time = simulation_distance_ / vmag;
  // double dt = sim_time / simulation_sample_number_;

  traj.set_duration(dt);

  Eigen::Vector3f loop_velocity;

  // sample_target_velocity is our target velocity within acc limits for one
  // timestep
  loop_velocity = sample_target_velocity;
  traj.set_x_velocity(sample_target_velocity[0]);
  traj.set_y_velocity(sample_target_velocity[1]);
  traj.set_angular_velocity(sample_target_velocity[2]);

  RCLCPP_DEBUG(logger_,
               "simulation_sample_number=%u, simulation_time=%lf, df=%lf, "
               "px=%lf, py=%lf, pth=%lf",
               simulation_sample_number_, simulation_time_, dt, current_point.x,
               current_point.y, current_point.angle);

  // simulate the trajectory
  for (uint32_t i = 0; i < simulation_sample_number_; ++i) {
    // add the point to the trajectory
    traj.add_point(current_point.x, current_point.y, current_point.angle);

    // update the position of the robot using the velocities passed in
    current_point = compute_next_point(current_point, loop_velocity, dt);
  }
  // add the latest point
  traj.add_point(current_point.x, current_point.y, current_point.angle);

  // print_trajectory(traj);

  return true; // trajectory has at least one point
}

point_2d TrajectoryGenerator::compute_next_point(
    point_2d &current_point, const Eigen::Vector3f &velocity, double dt) {
  point_2d new_point;
  double point_x = current_point.x;
  double point_y = current_point.y;
  double point_angle = current_point.angle;
  double sample_velocity_x = velocity[0];
  double sample_velocity_y = velocity[1];
  double sample_velocity_theta = velocity[2];

  new_point.x = point_x + (sample_velocity_x * cos(point_angle) +
                           sample_velocity_y * cos(M_PI_2 + point_angle)) *
                              dt;
  new_point.y = point_y + (sample_velocity_x * sin(point_angle) +
                           sample_velocity_y * sin(M_PI_2 + point_angle)) *
                              dt;
  new_point.angle = point_angle + sample_velocity_theta * dt;
  return new_point;
}

void TrajectoryGenerator::print_trajectory(Trajectory &traj) {
  double px, py, pth;
  std::string traj_str;
  double vel_x = traj.get_x_velocity();
  double vel_y = traj.get_y_velocity();
  double vel_angle = traj.get_angular_velocity();
  if (vel_y > 0.1) {
    return;
  }

  traj_str = "(vel:" + std::to_string(vel_x) + "," + std::to_string(vel_y) +
             "," + std::to_string(vel_angle) + ")";
  for (uint32_t i = 0; i < traj.get_points_size(); ++i) {
    traj.get_point(i, px, py, pth);
    traj_str += "[" + std::to_string(i) + ":" + std::to_string(px) + "," +
                std::to_string(py) + "]";
  }
  RCLCPP_WARN(logger_, "traj:%s", traj_str.c_str());
}
} // namespace navigation_manager
} // namespace qrb