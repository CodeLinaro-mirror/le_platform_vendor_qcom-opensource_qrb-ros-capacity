/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "oscillation_cost_function.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cmath>

namespace qrb {
namespace navigation_manager {

OscillationCostFunction::OscillationCostFunction() {}

OscillationCostFunction::~OscillationCostFunction() {}

double OscillationCostFunction::score_trajectory(Trajectory &traj,
                                                 bool is_last) {
  /*if (forward_x_only_flag_ && (traj.get_x_velocity() < 0.0)) {
    RCLCPP_ERROR(logger_, "forward_x_only_flag_ is true, x_vel(%lf)",
  traj.get_x_velocity()); return (double)Invalid_Trajectory::OSCILLATION;
  }

  if (forward_x_forbidden_flag_ && (traj.get_x_velocity() > 0.0)) {
    RCLCPP_ERROR(logger_, "forward_x_forbidden_flag_ is true, x_vel(%lf)",
  traj.get_x_velocity()); return (double)Invalid_Trajectory::OSCILLATION;
  }

  if (forward_y_positive_flag_ && (traj.get_y_velocity() < 0.0)) {
    RCLCPP_ERROR(logger_, "forward_y_positive_flag_ is true, x_vel(%lf)",
  traj.get_y_velocity()); return (double)Invalid_Trajectory::OSCILLATION;
  }

  if (forward_y_forbidden_flag_ && (traj.get_y_velocity() > 0.0)) {
    RCLCPP_ERROR(logger_, "forward_y_forbidden_flag_ is true, x_vel(%lf)",
  traj.get_y_velocity()); return (double)Invalid_Trajectory::OSCILLATION;
  }

  if (counterclockwise_rotaion_positive_flag_ && (traj.get_angular_velocity() <
  0.0)) { RCLCPP_ERROR(logger_, "counterclockwise_rotaion_positive_flag_ is
  true, x_vel(%lf)", traj.get_angular_velocity()); return
  (double)Invalid_Trajectory::OSCILLATION;
  }

  if (counterclockwise_rotaion_forbidden_flag_ && (traj.get_angular_velocity() >
  0.0)) { RCLCPP_ERROR(logger_, "counterclockwise_rotaion_forbidden_flag_ is
  true, x_vel(%lf)", traj.get_angular_velocity()); return
  (double)Invalid_Trajectory::OSCILLATION;
  }*/

  return 0.0;
}

void OscillationCostFunction::set_oscillation_reset_distance(double distance,
                                                             double angle) {
  oscillation_reset_distance_ = distance;
  oscillation_reset_angle_ = angle;
}

void OscillationCostFunction::update_oscillation_flags(point_2d point,
                                                       Trajectory *traj,
                                                       double min_vel_trans) {
  if (traj->get_cost() >= 0) {
    if (set_oscillation_flags(traj, min_vel_trans)) {
      previous_point_ = point;
    }
    // if we've got restrictions... check if we can reset any oscillation flags
    if (forward_x_only_flag_ || forward_x_forbidden_flag_ ||
        forward_y_only_flag_ || forward_y_forbidden_flag_ ||
        counterclockwise_rotaion_only_flag_ ||
        counterclockwise_rotaion_forbidden_flag_) {
      reset_oscillation_flags_if_possible(point, previous_point_);
    }
  }
}

void OscillationCostFunction::reset_oscillation_flags_if_possible(
    const point_2d &point, const point_2d &prev_point) {
  double x_diff = point.x - prev_point.x;
  double y_diff = point.y - prev_point.y;
  double sq_distance = x_diff * x_diff + y_diff * y_diff;

  double theta_diff = point.angle - prev_point.angle;

  // if we've moved far enough... we can reset our flags
  if (sq_distance > oscillation_reset_distance_ * oscillation_reset_distance_ ||
      fabs(theta_diff) > oscillation_reset_angle_) {
    reset_oscillation_flags();
  }
}

void OscillationCostFunction::reset_oscillation_flags() {
  forward_x_positive_flag_ = false;
  forward_x_negative_flag_ = false;
  forward_x_forbidden_flag_ = false;
  forward_x_only_flag_ = false;

  forward_y_positive_flag_ = false;
  forward_y_negative_flag_ = false;
  forward_y_forbidden_flag_ = false;
  forward_y_only_flag_ = false;

  counterclockwise_rotaion_positive_flag_ = false;
  counterclockwise_rotaion_negative_flag_ = false;
  counterclockwise_rotaion_forbidden_flag_ = false;
  counterclockwise_rotaion_only_flag_ = false;
}

bool OscillationCostFunction::set_oscillation_flags(Trajectory *traj,
                                                    double min_vel_trans) {
  bool set_flag = false;
  // set oscillation flags for forward or backward movement in x direction
  if (traj->get_x_velocity() < 0.0) {
    if (forward_x_positive_flag_) {
      forward_x_forbidden_flag_ = true;
      set_flag = true;
    }
    // The current speed is negative, and the next time it is best to also be
    // negative maintaining the same direction to avoid oscillations
    forward_x_positive_flag_ = false;
    forward_x_negative_flag_ = true;
  }
  if (traj->get_x_velocity() > 0.0) {
    if (forward_x_negative_flag_) {
      forward_x_only_flag_ = true;
      set_flag = true;
    }
    forward_x_positive_flag_ = true;
    forward_x_negative_flag_ = false;
  }

  // set oscillation flags for lateral movement and rotation
  // when the AMR is not moving forward at all in x direction
  if (fabs(traj->get_x_velocity()) <= min_vel_trans) {
    // check negative lateral movement that means forward in y direction
    if (traj->get_y_velocity() < 0) {
      if (forward_y_positive_flag_) {
        forward_y_forbidden_flag_ = true;
        set_flag = true;
      }
      forward_y_positive_flag_ = false;
      forward_y_negative_flag_ = true;
    }

    // check positive lateral movement that means forward in y direction
    if (traj->get_y_velocity() > 0) {
      if (forward_y_negative_flag_) {
        forward_y_only_flag_ = true;
        set_flag = true;
      }
      forward_y_positive_flag_ = true;
      forward_y_negative_flag_ = false;
    }

    // check negative rotation that means clockwise rotation in angular
    // direction
    if (traj->get_angular_velocity() < 0) {
      if (counterclockwise_rotaion_positive_flag_) {
        counterclockwise_rotaion_forbidden_flag_ = true;
        set_flag = true;
      }
      counterclockwise_rotaion_positive_flag_ = false;
      counterclockwise_rotaion_negative_flag_ = true;
    }

    // check positive rotation that means counterclockwise rotation in angular
    // direction
    if (traj->get_angular_velocity() > 0) {
      if (counterclockwise_rotaion_negative_flag_) {
        counterclockwise_rotaion_only_flag_ = true;
        set_flag = true;
      }
      counterclockwise_rotaion_positive_flag_ = true;
      counterclockwise_rotaion_negative_flag_ = false;
    }
  }
  return set_flag;
}
} // namespace navigation_manager
} // namespace qrb