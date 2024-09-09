/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory.hpp"

namespace qrb {
namespace navigation_manager {

Trajectory::Trajectory()
    : x_vel_(0.0), y_vel_(0.0), theta_vel_(0.0), cost_(-1.0) {}

Trajectory::Trajectory(double x_vel, double y_vel, double theta_vel,
                       double duration, uint32_t number_points)
    : x_vel_(x_vel), y_vel_(y_vel), theta_vel_(theta_vel), cost_(-1.0),
      duration_(duration), points_x_(number_points), points_y_(number_points),
      points_theta_(number_points) {}

Trajectory::~Trajectory() {}

void Trajectory::get_point(uint32_t index, double &x, double &y,
                           double &theta) {
  uint32_t len = points_x_.size();
  if (len <= index) {
    return;
  }

  len = points_y_.size();
  if (len <= index) {
    return;
  }

  x = points_x_[index];
  y = points_y_[index];
  theta = points_theta_[index];
}

void Trajectory::set_point(uint32_t index, double x, double y, double theta) {
  uint32_t len = points_x_.size();
  if (len <= index) {
    return;
  }

  len = points_y_.size();
  if (len <= index) {
    return;
  }

  points_x_[index] = x;
  points_y_[index] = y;
  points_theta_[index] = theta;
}

void Trajectory::add_point(double x, double y, double theta) {
  points_x_.push_back(x);
  points_y_.push_back(y);
  points_theta_.push_back(theta);
}

void Trajectory::reset_points() {
  points_x_.clear();
  points_y_.clear();
  points_theta_.clear();
}

void Trajectory::get_end_point(double &x, double &y, double &theta) {
  x = points_x_.back();
  y = points_y_.back();
  theta = points_theta_.back();
}

uint32_t Trajectory::get_points_size() { return points_x_.size(); }

double Trajectory::get_x_velocity() { return x_vel_; }

void Trajectory::set_x_velocity(double vel) { x_vel_ = vel; }

double Trajectory::get_y_velocity() { return y_vel_; }

void Trajectory::set_y_velocity(double vel) { y_vel_ = vel; }

double Trajectory::get_angular_velocity() { return theta_vel_; }

void Trajectory::set_angular_velocity(double vel) { theta_vel_ = vel; }

double Trajectory::get_cost() { return cost_; }

void Trajectory::set_cost(double cost) { cost_ = cost; }

double Trajectory::get_duration() { return duration_; }

void Trajectory::set_duration(double duration) { duration_ = duration; }

void Trajectory::get_shape_point(uint32_t index, double &x, double &y,
                                 double &theta) {
  uint32_t len = shape_points_x_.size();
  if (len <= index) {
    return;
  }

  len = shape_points_y_.size();
  if (len <= index) {
    return;
  }

  x = shape_points_x_[index];
  y = shape_points_y_[index];
  theta = shape_points_theta_[index];
}

void Trajectory::add_shape_point(double x, double y, double theta) {
  shape_points_x_.push_back(x);
  shape_points_y_.push_back(y);
  shape_points_theta_.push_back(theta);
}

void Trajectory::reset_shape_points() {
  shape_points_x_.clear();
  shape_points_y_.clear();
  shape_points_theta_.clear();
}

uint32_t Trajectory::get_shape_points_size() { return shape_points_x_.size(); }

double Trajectory::get_shape_cost() { return shape_cost_; }

void Trajectory::set_shape_cost(double cost) { shape_cost_ = cost; }

uint32_t Trajectory::get_id() { return id_; }

void Trajectory::set_id(uint32_t id) { id_ = id; }
} // namespace navigation_manager
} // namespace qrb
