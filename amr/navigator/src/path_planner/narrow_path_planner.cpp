/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/narrow_path_planner.hpp"

#include <pthread.h>

#include <cmath>
#include <functional>
#include <memory>

namespace navigator
{
NarrowPathPlanner::NarrowPathPlanner(std::shared_ptr<ReducedTwistServiceClient>& twist_client)
  : twist_client_(twist_client)
{
}

NarrowPathPlanner::~NarrowPathPlanner()
{
}

// call this function need call set_current_type before.
void NarrowPathPlanner::start_narrow_path_navigation(point_2d start_point, point_2d end_point)
{
}

void NarrowPathPlanner::stop_navigation()
{
}

void NarrowPathPlanner::set_current_type(int type)
{
  current_type_ = type;
}

int NarrowPathPlanner::get_current_type()
{
  return current_type_;
}

bool NarrowPathPlanner::is_angle_equal(point_2d end_point)
{
  return fabs(current_point_.angle - end_point.angle) < ANGLE_TOLERANCE;
}

bool NarrowPathPlanner::is_position_equal(point_2d end_point)
{
  return (fabs(current_point_.x - end_point.x) < POSITION_TOLERANCE) &&
         (fabs(current_point_.y - end_point.y) < POSITION_TOLERANCE);
}

bool NarrowPathPlanner::is_equal(point_2d end_point)
{
  return is_position_equal(end_point) && is_angle_equal(end_point);
}

void NarrowPathPlanner::set_current_phase(uint8_t phase)
{
  current_phase_ = phase;
}

uint8_t NarrowPathPlanner::get_current_phase()
{
  return current_phase_;
}

void NarrowPathPlanner::wait_for_phase(uint8_t phase)
{
}

void NarrowPathPlanner::notify_phase_completed(uint8_t phase)
{
}

double NarrowPathPlanner::get_adjusted_linear_odom(point_2d end_point)
{
  return 0;
}

double NarrowPathPlanner::get_adjusted_angle(point_2d end_point)
{
  return end_point.angle - current_point_.angle;
}

void NarrowPathPlanner::get_adjusted_point_vector(point_2d end_point, int division,
                                                  std::vector<point_2d>& vector)
{
}

void NarrowPathPlanner::get_adjusted_point(double adjusted_angle, point_2d& adjusted_angle_point)
{
}

void NarrowPathPlanner::create_path_planner_thread()
{
}

void NarrowPathPlanner::destroy_path_planner_thread()
{
}

void NarrowPathPlanner::create_path_confirmer_thread()
{
}

void NarrowPathPlanner::destroy_path_confirmer_thread()
{
}

void NarrowPathPlanner::update_current_point(point_2d current_point)
{
}

void NarrowPathPlanner::get_current_point(point_2d& current_point)
{
}

}  // namespace navigator