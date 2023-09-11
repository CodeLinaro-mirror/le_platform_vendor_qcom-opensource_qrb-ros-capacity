/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_NARROW_PATH_PLANNER
#define NAVIGATOR_NARROW_PATH_PLANNER

#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "common/common.hpp"
#include "reduced_twist_service_client.hpp"

namespace navigator
{
class NarrowPathPlanner
{
private:
  const double POSITION_TOLERANCE = 0.05;
  const double ANGLE_TOLERANCE = 0.1;
  // notice: current point -> start point 可能距离太短，划分多段时会导致刚走没多久就停下
  const int DIVISION = 2;  // current point -> start point -> end point 分成几段

  std::mutex phase_mtx_;
  std::condition_variable phase_cv_;
  std::mutex point_mtx_;
  std::condition_variable point_cv_;
  bool send_goal_;

  std::shared_ptr<ReducedTwistServiceClient> twist_client_;
  bool running_;
  std::shared_ptr<std::thread> thread_path_planner_;
  std::shared_ptr<std::thread> thread_path_confirmer_;

  volatile point_2d current_point_;
  // point_2d current_point_;
  point_2d adjusted_point_;
  point_2d start_point_;
  point_2d end_point_;

  uint8_t current_phase_;

  bool is_point_update_;
  int current_type_;

  const static uint8_t PHASE_INVALID = 99;
  const static uint8_t PHASE_1 = 1;  // adjust angle
  const static uint8_t PHASE_2 = 2;  // move to start point
  const static uint8_t PHASE_3 = 3;  // adjust angle
  const static uint8_t PHASE_4 = 4;  // move to end point

  void create_path_planner_thread();
  void create_path_confirmer_thread();
  void destroy_path_planner_thread();
  void destroy_path_confirmer_thread();

  double get_adjusted_angle(point_2d end_point);
  void get_adjusted_point(double adjusted_angle, point_2d& adjusted_angle_point);
  void get_current_point(point_2d& current_point);
  double get_adjusted_linear_odom(point_2d end_point);
  void get_adjusted_point_vector(point_2d end_point, int division, std::vector<point_2d>& vector);

  bool is_angle_equal(point_2d end_point);
  bool is_equal(point_2d end_point);
  bool is_position_equal(point_2d end_point);

  uint8_t get_current_phase();
  void notify_phase_completed(uint8_t phase);
  void set_current_phase(uint8_t phase);
  void wait_for_phase(uint8_t phase);

public:
  static std::string phase_to_string(int phase)
  {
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
  void start_narrow_path_navigation(point_2d start_point, point_2d end_point);
  void stop_navigation();
  void update_current_point(point_2d current_point);
  explicit NarrowPathPlanner(std::shared_ptr<ReducedTwistServiceClient>& twist_client);
  ~NarrowPathPlanner();
};

}  // namespace navigator

#endif