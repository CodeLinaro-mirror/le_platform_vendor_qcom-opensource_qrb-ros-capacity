/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_NARROW_PATH_PLANNER
#define NAVIGATION_MANAGER_NARROW_PATH_PLANNER

#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "common/common.hpp"
#include "reduced_twist_service_client.hpp"

namespace qrb {
namespace navigation_manager {

class NarrowPathPlanner {
private:
  const double POSITION_TOLERANCE = 0.05;
  const double ANGLE_TOLERANCE = 0.1;
  // notice: current point -> start point
  // The distance may be too short,
  // dividing it into multiple sections may cause it to stop shortly after
  // walking
  const int DIVISION = 2; // current point -> start point -> end point, divide
                          // into several sections

  std::mutex phase_mtx_;
  std::condition_variable phase_cv_;
  std::mutex point_mtx_;
  bool send_goal_;

  std::shared_ptr<ReducedTwistServiceClient> twist_client_;
  // std::shared_ptr<navigation_manager::LaserFeatureROS> narrow_nav_;
  bool running_;
  bool local_narrow_running_;
  std::shared_ptr<std::thread> thread_path_planner_;
  std::shared_ptr<std::thread> thread_path_confirmer_;
  std::shared_ptr<std::thread> thread_local_narrow_confirmer_;

  volatile point_2d current_point_;
  // point_2d current_point_;
  point_2d adjusted_point_;
  point_2d start_point_;
  point_2d end_point_;

  uint8_t current_phase_;

  int current_type_;

  const static uint8_t PHASE_INVALID = 99;
  const static uint8_t PHASE_1 = 1; // adjust angle
  const static uint8_t PHASE_2 = 2; // move to start point
  const static uint8_t PHASE_3 = 3; // adjust angle
  const static uint8_t PHASE_4 = 4; // move to end point

  void create_path_planner_thread();
  void create_path_confirmer_thread();
  void destroy_path_planner_thread();
  void destroy_path_confirmer_thread();
  void create_local_narrow_confirmer_thread();
  void destroy_local_narrow_confirmer_thread();

  double get_adjusted_angle(point_2d &end_point);
  double get_adjusted_angle_of_two_points(point_2d &first_point,
                                          point_2d &second_point);
  void get_adjusted_point(double adjusted_angle,
                          point_2d &adjusted_angle_point);
  void get_current_point(point_2d &current_point);
  double get_adjusted_linear_odom(point_2d end_point);
  void get_adjusted_point_vector(point_2d end_point, int division,
                                 std::vector<point_2d> &vector);

  bool is_angle_equal(point_2d end_point);
  bool is_equal(point_2d end_point);
  bool is_position_equal(point_2d end_point);

  uint8_t get_current_phase();
  void notify_phase_completed(uint8_t phase);
  void set_current_phase(uint8_t phase);
  void wait_for_phase(uint8_t phase);

  void reinitialize_narrow_navigation_points(point_2d &start_point,
                                             point_2d &end_point);
  void create_stop_twist_object(geometry_msgs::msg::Twist &twist);
  void acquire_point_lock();
  void release_point_lock();
  bool check_narrow_nav();

  rclcpp::Logger logger_{rclcpp::get_logger("narrow_path_planner")};

public:
  static std::string phase_to_string(int phase) {
    std::string message;
    switch (phase) {
    case PHASE_1:
      message = "PHASE_1";
      break;
    case PHASE_2:
      message = "PHASE_2";
      break;
    case PHASE_3:
      message = "PHASE_3";
      break;
    case PHASE_4:
      message = "PHASE_4";
      break;
    default:
      message = "INVALID";
      break;
    }
    return message;
  }

  const static int TYPE_TF = 100;
  const static int TYPE_ODOM = 101;

  void set_current_type(int type);
  int get_current_type();
  void start_narrow_path_navigation(point_2d &start_point, point_2d &end_point);
  void stop_navigation();
  void update_current_point(point_2d &current_point);
  bool change_mode(uint8_t mode);
  void adjust_angle(double angle, double target_angle);
  void adjust_linear_odom(double odom, point_2d &target_point);
  void notify_amr_exception(bool exception);
  void retreat(double dist);

  NarrowPathPlanner(std::shared_ptr<ReducedTwistServiceClient> &twist_client);
  ~NarrowPathPlanner();
};

} // namespace navigation_manager
} // namespace qrb
#endif