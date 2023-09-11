/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef GLOBAL_PATH_PLANNER_HPP_
#define GLOBAL_PATH_PLANNER_HPP_

#include <pthread.h>
#include <stdlib.h>
#include <mutex>
#include <queue>
#include <condition_variable>

#include "common/common.hpp"

#include "path_planner/path_planner.hpp"


namespace navigator
{
/**
 * @enum navigator::NavigationState
 * @desc Enum class representing the state of navigation.
 */
enum class NavigationState
{
  IDLE = 1,       // there is no navigation
  PLANNING = 2,   // Planning global navigation path before starting navigation
  NAVIGATING = 3  // AMR is navigating
};

typedef std::function<void(uint64_t request_id, bool result)> navigation_completed_func_t;

enum class NavigationCompleteType
{
  Success = 1,
  Stop_request = 2,
  Stop_new_navigation = 3,
  Stop_exception = 4,
};

class NavigationMsg
{
public:
  const static int REQUEST_NAVIGATION = 1;
  const static int STOP_NAVIGATION = 2;
  const static int AMR_EXCEPTION = 3;
  const static int ARRIVE_TAEGET = 4;

  int type;
  uint64_t id;
  point_2d start_point;
  point_2d end_point;
  point_2d current_point;

  static std::string msg_to_string(int msg)
  {
    std::string message;
    switch (msg) {
      case REQUEST_NAVIGATION:
        message = "REQUEST_NAVIGATION";
        break;
      case STOP_NAVIGATION:
        message = "STOP_NAVIGATION";
        break;
      case AMR_EXCEPTION:
        message = "AMR_EXCEPTION";
        break;
      case ARRIVE_TAEGET:
        message = "ARRIVE_TAEGET";
        break;
      default:
        message = "INVALID";
        break;
    }
    return message;
  }
};

class MessageQueue
{
public:
  void push(const NavigationMsg& msg)
  {

  }

  void wait(NavigationMsg& msg)
  {

  }

  size_t size()
  {

  }

  void notify()
  {
  }

private:
  std::queue<NavigationMsg> queue_;
  std::mutex mtx_;
  std::condition_variable cv_;
};

class GlobalPathPlanner : public navigator::PathPlanner
{
public:
  explicit GlobalPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                             std::shared_ptr<LocalPathPlanner>& local_path_planner,
                             std::shared_ptr<MannualMarker>& mannual_marker,
                             std::shared_ptr<NavPlanner> & algorithm,
                             std::shared_ptr<CostMap2DROS>& cost_map_generator,
                             std::shared_ptr<PathPublisher>& pub);

  ~GlobalPathPlanner();

  uint64_t request_navigation();

  bool request_stop_navigation();
  void register_navigation_callback(navigation_completed_func_t cb);

  void handle_amr_exception() override;
  bool arrive_final_target_point_scope(point_2d& current_point, point_2d& final_point) override;

  void create_path_planner_thread(const std::vector<std::vector<point_2d>>& path_list) override;
  void timer_update() override;
  void ondemand_update(std::vector<point_2d> executing_path, int index) override;
  bool start_path_navigation_without_narrow_area(std::vector<std::vector<point_2d>>& path_list) override;
  void start_path_navigation_include_narrow_area(const std::vector<std::vector<point_2d>>& path_list) override;

  bool update_current_pose();

private:
  /**
   * @desc Create a thread
   * @param thread_name the thread name
   */
  void create_path_planner_msg_thread(std::string thread_name);

  /**
   * @desc handle message form queue
   */
  static void* handle_message(void* arg);

  /**
   * @desc handle message form queue
   */
  void handle_message_inner();

  /**
   * @desc send msg to queue
   * @param msg the NavigationMsg object
   */
  void send_message(NavigationMsg msg);

  uint64_t create_message_id();

  /**
   * @desc update state machine state
   * @param msg the NavigationMsg object
   */
  void update_state(NavigationMsg msg);

  /**
   * @desc change state machine state
   * @param state the NavigationState object
   */
  void enter_state(NavigationState state);

  void planning_path();

  void stop_global_path_navigation();

  bool deviation_from_path(point_2d);

  uint32_t get_path_update_duration();

  void notify_current_path_navigation_complete(bool is_arrive_target);

  bool is_valid_navigation_global_path(std::vector<point_2d>& path);

  std::string state_to_string(NavigationState state);

  void get_current_executing_path(std::vector<point_2d>& path);

  void print_navigation_global_path(vector<point_2d> path);

  MessageQueue queue_;

  pthread_t thread_;
  std::mutex msg_mutex_;
  uint64_t msg_id_ = 0;
  std::shared_ptr<std::thread> thread_handle_msg_;
  NavigationState current_state_ = NavigationState::IDLE;
  static GlobalPathPlanner* m_GlobalPathPlanner;
  point_2d start_point_;
  std::vector<navigation_completed_func_t> navigation_cb_;
  uint64_t current_navigation_msg_id_ = 0;
  bool executing_path_is_p2p_;
  char* thread_name_;
};

}  // namespace navigator

#endif  // GLOBAL_PATH_PLANNER_HPP_
