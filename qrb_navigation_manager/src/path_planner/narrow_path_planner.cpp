/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/narrow_path_planner.hpp"

#include <pthread.h>

#include <cmath>
#include <functional>
#include <memory>
#include "unistd.h"

namespace qrb {
namespace navigation_manager {

NarrowPathPlanner::NarrowPathPlanner(
    std::shared_ptr<ReducedTwistServiceClient> &twist_client)
    : twist_client_(twist_client) {}

NarrowPathPlanner::~NarrowPathPlanner() { stop_navigation(); }

// call this function need call set_current_type before.
void NarrowPathPlanner::start_narrow_path_navigation(point_2d &start_point,
                                                     point_2d &end_point) {
  reinitialize_narrow_navigation_points(start_point, end_point);
  point_2d current_point;
  get_current_point(current_point);
  RCLCPP_INFO(logger_, "============================START NARROW PATH "
                       "NAVIGATION=============================");
  RCLCPP_INFO(
      logger_,
      "start narrow path navigation from (%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f),"
      " current point(%.2f,%.2f,%.2f)",
      start_point_.x, start_point_.y, start_point_.angle, end_point_.x,
      end_point_.y, end_point_.angle, current_point.x, current_point.y,
      current_point.angle);
  // narrow_nav_->set_end_point(end_point_);
  // narrow_nav_->preparing_narrow_navigation(true);
  // wait 2s
  usleep(2 * 1000 * 1000);
  bool narrow_nav_ready = check_narrow_nav();
  if (narrow_nav_ready) {
    RCLCPP_INFO(logger_, "start narrow navigation by local narrow planner");
    // narrow_nav_->start_narrow_navigation();
  } else {
    RCLCPP_INFO(logger_, "start narrow navigation by narrow path planner");
    running_ = true;
    create_path_planner_thread();
    local_narrow_running_ = true;
    create_local_narrow_confirmer_thread();
  }
}

void NarrowPathPlanner::notify_amr_exception(bool exception) {
  // narrow_nav_->notify_amr_exception(exception);
}

void NarrowPathPlanner::stop_navigation() {
  RCLCPP_INFO(logger_, "============================STOP NARROW PATH "
                       "NAVIGATION=============================");

  geometry_msgs::msg::Twist stop_twist;
  create_stop_twist_object(stop_twist);
  twist_client_->send_velocity(stop_twist);

  // narrow_nav_->preparing_narrow_navigation(false);
  // narrow_nav_->finish_narrow_navigation();

  running_ = false;
  destroy_path_planner_thread();

  local_narrow_running_ = false;
  destroy_local_narrow_confirmer_thread();
}

void NarrowPathPlanner::set_current_type(int type) { current_type_ = type; }

int NarrowPathPlanner::get_current_type() { return current_type_; }

void NarrowPathPlanner::retreat(double dist) { twist_client_->retreat(dist); }

bool NarrowPathPlanner::change_mode(uint8_t mode) {
  return twist_client_->change_mode(mode);
}

void NarrowPathPlanner::adjust_angle(double angle, double target_angle) {
  twist_client_->adjust_angle(angle, target_angle);
}

void NarrowPathPlanner::adjust_linear_odom(double odom,
                                           point_2d &target_point) {
  twist_client_->adjust_linear_odom(odom, target_point);
}

bool NarrowPathPlanner::is_angle_equal(point_2d end_point) {
  return fabs(current_point_.angle - end_point.angle) < ANGLE_TOLERANCE;
}

bool NarrowPathPlanner::is_position_equal(point_2d end_point) {
  return (fabs(current_point_.x - end_point.x) < POSITION_TOLERANCE) &&
         (fabs(current_point_.y - end_point.y) < POSITION_TOLERANCE);
}

bool NarrowPathPlanner::is_equal(point_2d end_point) {
  return is_position_equal(end_point) && is_angle_equal(end_point);
}

void NarrowPathPlanner::set_current_phase(uint8_t phase) {
  current_phase_ = phase;
}

uint8_t NarrowPathPlanner::get_current_phase() { return current_phase_; }

// Is there a double check in the wait for phase to check the current task
// completion status
void NarrowPathPlanner::wait_for_phase(uint8_t phase) {
  RCLCPP_INFO(logger_, "wait for phase: %s", phase_to_string(phase).c_str());
  std::unique_lock<std::mutex> lck(phase_mtx_);
  current_phase_ = phase * 10;
  send_goal_ = true;
  if (!running_) {
    return;
  }
  phase_cv_.wait(lck);
}

void NarrowPathPlanner::notify_phase_completed(uint8_t phase) {
  RCLCPP_INFO(logger_, "notify_phase_completed: %s",
              phase_to_string(phase).c_str());
  std::unique_lock<std::mutex> lck(phase_mtx_);
  current_phase_ = phase;
  phase_cv_.notify_one();
}

double NarrowPathPlanner::get_adjusted_linear_odom(point_2d end_point) {
  double distance_x = end_point.x - current_point_.x;
  double distance_y = end_point.y - current_point_.y;
  double distance = sqrt(distance_x * distance_x + distance_y * distance_y);
  return distance;
}

double NarrowPathPlanner::get_adjusted_angle(point_2d &end_point) {
  return end_point.angle - current_point_.angle;
}

double
NarrowPathPlanner::get_adjusted_angle_of_two_points(point_2d &first_point,
                                                    point_2d &second_point) {
  double target_angle;
  double val;
  double delta_x = second_point.x - first_point.x;
  double delta_y = second_point.y - first_point.y;

  double delta_xy = hypot(delta_x, delta_y);
  RCLCPP_INFO(logger_,
              "first_point(%.2f,%.2f,%.2f), second_point(%.2f,%.2f,%.2f),"
              " delta_x=%.2f, delta_y=%.2f, delta_xy=%.2f",
              first_point.x, first_point.y, first_point.angle, second_point.x,
              second_point.y, second_point.angle, delta_x, delta_y, delta_xy);
  if (delta_xy != 0) {
    val = asin(delta_y / delta_xy);
  } else {
    val = M_PI_2;
  }
  if ((delta_x < 0) && (delta_y >= 0)) {
    // Quadrant 2
    target_angle = M_PI - val;
  } else if ((delta_x < 0) && (delta_y < 0)) {
    // Quadrant 3
    target_angle = -M_PI - val;
  } else {
    // Quadrant 1&4
    target_angle = val;
  }
  return target_angle;
}

void NarrowPathPlanner::get_adjusted_point_vector(
    point_2d end_point, int division, std::vector<point_2d> &vector) {
  point_2d temp;
  temp.angle = current_point_.angle;
  for (int i = 0; i < division; i++) {
    temp.x = ((i + 1) * end_point.x + (division - i - 1) * current_point_.x) /
             division;
    temp.y = ((i + 1) * end_point.y + (division - i - 1) * current_point_.y) /
             division;
    vector.emplace_back(temp);
  }
}

void NarrowPathPlanner::get_adjusted_point(double adjusted_angle,
                                           point_2d &adjusted_angle_point) {
  adjusted_angle_point.x = current_point_.x;
  adjusted_angle_point.y = current_point_.y;
  adjusted_angle_point.angle = current_point_.angle + adjusted_angle;
}

void NarrowPathPlanner::create_path_planner_thread() {
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "NARROW_PLANNER");
    double angle;
    double odom;

    RCLCPP_INFO(logger_, "run in the loop again");
    if (!is_equal(start_point_)) {
      RCLCPP_INFO(logger_, "current point is not equal to start point");
      point_2d current_point;
      get_current_point(current_point);
      double target_angle =
          get_adjusted_angle_of_two_points(current_point, start_point_);
      angle = target_angle - current_point.angle;
      if (angle != 0) {
        set_current_phase(PHASE_1);
        RCLCPP_INFO(logger_, "rotate at the angle of stat point (%f, %f, %f)",
                    start_point_.x, start_point_.y, start_point_.angle);
        twist_client_->adjust_angle(angle, target_angle);
        if (!running_) {
          RCLCPP_WARN(logger_, "exit narrow navigation on phase 1");
          return;
        }
        // wait_for_phase(PHASE_1);
      }
      odom = get_adjusted_linear_odom(start_point_);
      if (odom != 0) {
        set_current_phase(PHASE_2);
        RCLCPP_INFO(logger_, "go to start point (%f, %f, %f)", start_point_.x,
                    start_point_.y, start_point_.angle);
        twist_client_->adjust_linear_odom(odom, start_point_);
        if (!running_) {
          RCLCPP_WARN(logger_, "exit narrow navigation on phase 2");
          return;
        }
        // wait_for_phase(PHASE_2);
      }
    }
    if (is_equal(end_point_)) {
      RCLCPP_INFO(logger_, "arrive the end point of narrow area");
      return;
    }
    angle = get_adjusted_angle(end_point_);
    if (angle != 0) {
      set_current_phase(PHASE_3);
      RCLCPP_INFO(logger_, "rotate at the angle of end point (%f, %f, %f)",
                  end_point_.x, end_point_.y, end_point_.angle);
      twist_client_->adjust_angle(angle, end_point_.angle);
      if (!running_) {
        RCLCPP_WARN(logger_, "exit narrow navigation on phase 3");
        return;
      }
      // wait_for_phase(PHASE_3);
    }
    odom = get_adjusted_linear_odom(end_point_);
    if (odom != 0) {
      set_current_phase(PHASE_4);
      RCLCPP_INFO(logger_, "go to end point (%f, %f, %f)", end_point_.x,
                  end_point_.y, end_point_.angle);
      twist_client_->adjust_linear_odom(odom, end_point_);

      if (!running_) {
        RCLCPP_WARN(logger_, "exit narrow navigation on phase 4");
        return;
      }
      // wait_for_phase(PHASE_4);
    }
  };
  thread_path_planner_ = std::make_shared<std::thread>(fun);
}

void NarrowPathPlanner::destroy_path_planner_thread() {
  if (thread_path_planner_ && thread_path_planner_->joinable()) {
    thread_path_planner_->join();
    thread_path_planner_ = nullptr;
  }
}

// notice: When it is too frequent, it can lead to issuing duplicate commands,
// and the last forward command issued has not been completed yet
void NarrowPathPlanner::create_path_confirmer_thread() {
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "NARROW_CONFIRM");
    double angle;
    double odom;
    point_2d point;
    while (running_) {
      RCLCPP_INFO(logger_, "planner thread: run in the loop again");
      get_current_point(point);
      if (get_current_phase() == PHASE_1 * 10) {
        RCLCPP_INFO(logger_, "confirm thread: confirm in phase 1!");
        if (is_angle_equal(adjusted_point_)) {
          notify_phase_completed(PHASE_1);
          continue;
        }
        // confirmer manual alignment
        if (!send_goal_) {
          continue;
        }
        angle = get_adjusted_angle(adjusted_point_);
        twist_client_->adjust_angle(angle, adjusted_point_.angle);
      } else if (get_current_phase() == PHASE_2 * 10) {
        RCLCPP_INFO(logger_, "confirm thread: confirm in phase 2!");
        if (is_position_equal(adjusted_point_)) {
          notify_phase_completed(PHASE_2);
          continue;
        }
        if (!send_goal_) {
          continue;
        }
        odom = get_adjusted_linear_odom(adjusted_point_);
        twist_client_->adjust_linear_odom(odom, adjusted_point_);
      } else if (get_current_phase() == PHASE_3 * 10) {
        RCLCPP_INFO(logger_, "confirm thread: confirm in phase 3!");
        if (is_angle_equal(adjusted_point_)) {
          notify_phase_completed(PHASE_3);
          continue;
        }
        // confirmer manual alignment
        angle = get_adjusted_angle(adjusted_point_);
        twist_client_->adjust_angle(angle, adjusted_point_.angle);
      } else if (get_current_phase() == PHASE_4 * 10) {
        RCLCPP_INFO(logger_, "confirm thread: confirm in phase 4!");
        if (is_position_equal(adjusted_point_)) {
          notify_phase_completed(PHASE_4);
          if (is_position_equal(end_point_)) {
            RCLCPP_INFO(logger_, "confirm thread: thread "
                                 "finish!");
            break;
          }
          continue;
        }
        odom = get_adjusted_linear_odom(adjusted_point_);
        twist_client_->adjust_linear_odom(odom, adjusted_point_);
      }
    }
  };
  thread_path_confirmer_ = std::make_shared<std::thread>(fun);
}

void NarrowPathPlanner::destroy_path_confirmer_thread() {
  if (thread_path_confirmer_ && thread_path_confirmer_->joinable()) {
    thread_path_confirmer_->join();
    thread_path_confirmer_ = nullptr;
  }
}

void NarrowPathPlanner::update_current_point(point_2d &current_point) {
  RCLCPP_DEBUG(logger_, "update current point");
  twist_client_->update_current_point(current_point);
  // narrow_nav_->update_current_point(current_point);

  acquire_point_lock();
  current_point_.x = current_point.x;
  current_point_.y = current_point.y;
  current_point_.angle = current_point.angle;
  release_point_lock();
}

void NarrowPathPlanner::get_current_point(point_2d &current_point) {
  acquire_point_lock();
  current_point.x = current_point_.x;
  current_point.y = current_point_.y;
  current_point.angle = current_point_.angle;
  release_point_lock();
}

void NarrowPathPlanner::reinitialize_narrow_navigation_points(
    point_2d &start_point, point_2d &end_point) {
  // the angle of the narrow path set by the user may not be consistent with the
  // navigation and needs to be reinitialized, angle may be reversed
  double angle;
  double val;
  double delta_x = end_point.x - start_point.x;
  double delta_y = end_point.y - start_point.y;
  double delta_xy = hypot(delta_x, delta_y);

  if (delta_xy != 0) {
    val = asin(delta_y / delta_xy);
  } else {
    val = M_PI_2;
  }

  if ((delta_x < 0) && (delta_y >= 0)) {
    // Quadrant 2
    angle = M_PI - val;
  } else if ((delta_x < 0) && (delta_y < 0)) {
    // Quadrant 3
    angle = -M_PI - val;
  } else {
    // Quadrant 1&4
    angle = val;
  }

  start_point_.x = start_point.x;
  start_point_.y = start_point.y;
  start_point_.angle = angle;
  end_point_.x = end_point.x;
  end_point_.y = end_point.y;
  end_point_.angle = angle;
  RCLCPP_INFO(
      logger_,
      "reinitialize_narrow_navigation_points, start_point(%.2f,%.2f,%.2f),"
      " end_point(%.2f,%.2f,%.2f), reinitialize angle=%.2f",
      start_point.x, start_point.y, start_point.angle, end_point.x, end_point.y,
      end_point.angle, angle);
}

void NarrowPathPlanner::create_stop_twist_object(
    geometry_msgs::msg::Twist &twist) {
  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
}

void NarrowPathPlanner::acquire_point_lock() { point_mtx_.lock(); }

void NarrowPathPlanner::release_point_lock() { point_mtx_.unlock(); }

bool NarrowPathPlanner::check_narrow_nav() {
  bool res = false;
  for (uint8_t i = 0; i < 3; i++) {
    // res = narrow_nav_->can_narrow_nav();
    RCLCPP_DEBUG(logger_, "check_narrow_nav(%d) = %d", i, res);
    if (!res) {
      RCLCPP_INFO(logger_, "local narrow planner is not ready(%d)", i);
      break;
    }
    // wait 200ms
    usleep(200 * 1000);
  }
  return res;
}

void NarrowPathPlanner::create_local_narrow_confirmer_thread() {
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "LOCAL_NARROW_CONFIRM");
    while (local_narrow_running_) {
      bool narrow_nav_ready = check_narrow_nav();
      if (narrow_nav_ready) {
        RCLCPP_INFO(
            logger_,
            "start narrow navigation by local narrow planner............");
        // narrow_nav_->start_narrow_navigation();

        RCLCPP_INFO(
            logger_,
            "stop narrow navigation by narrow path planner..............");
        running_ = false;
        destroy_path_planner_thread();

        local_narrow_running_ = false;
        return;
      }
      // wait 200ms
      usleep(200 * 1000);
    }
  };
  thread_local_narrow_confirmer_ = std::make_shared<std::thread>(fun);
}

void NarrowPathPlanner::destroy_local_narrow_confirmer_thread() {
  if (thread_local_narrow_confirmer_ &&
      thread_local_narrow_confirmer_->joinable()) {
    thread_local_narrow_confirmer_->join();
    thread_local_narrow_confirmer_ = nullptr;
  }
}
} // namespace navigation_manager
} // namespace qrb