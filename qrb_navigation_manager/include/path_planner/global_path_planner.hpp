/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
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
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "path_planner/path_planner.hpp"
#include "path_planner/local_path_planner.hpp"
#include "virtual_path_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#define BASE_BLOCK_THRESHOLD 25           // 5s = 25 * 200ms
#define BASE_BLOCK_DISTANCE_THRESHOLD 3   //meters
#define GOAL_SCOPE 0.2
#define ERROR_RANGE 0.01
#define BREAK_EMERGENCY_DISTANCE 0.2     //meter
#define BREAK_INTERVAL_DISTANCE 0.02     //meter
#define BREAK_BASE_SHAPE_SAMPLE_COUNT 32
#define UPDATE_GLOBAL_PATH_THRESHOLD 10   //return navigation failed exceed 5*10 seconds
#define NAVIGATION_TIMEOUT_THRESHOLD 300  //return navigation failed exceed 0.2*25*12 seconds
#define UPDATE_PATH_INTERVAL_DURATION 10  //the interval between two updates needs to exceed 10 s

namespace qrb {
namespace navigation_manager {

/**
 * @enum navigation_manager::NavigationState
 * @desc Enum class representing the state of navigation.
 */
enum class NavigationState {
  IDLE = 1,      // there is no navigation
  PLANNING = 2,  // Planning global navigation path before starting navigation
  NAVIGATING = 3 // AMR is navigating
};

enum class NavigationCompleteType {
  Success = 1,
  Stop_request = 2,
  Stop_new_navigation = 3,
  Stop_exception = 4,
};

class NavigationMsg {
public:
  const static int REQUEST_NAVIGATION = 1;
  const static int STOP_NAVIGATION = 2;
  const static int AMR_EXCEPTION = 3;
  const static int ARRIVE_TAEGET = 4;
  const static int NAVIGATION_BY_SUB_PATH = 5;
  const static int UPDATE_NAVIGATION = 6;

  int type;
  uint8_t nav_type;
  uint64_t id;
  uint64_t count;
  point_2d start_point;
  point_2d end_point;
  point_2d current_point;
  bool exception;

  static std::string msg_to_string(int msg) {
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
      case NAVIGATION_BY_SUB_PATH:
        message = "NAVIGATION_BY_SUB_PATH";
        break;
      case UPDATE_NAVIGATION:
        message = "UPDATE_NAVIGATION";
        break;
      default:
        message = "INVALID";
        break;
    }
    return message;
  }
};

class MessageQueue {
public:
  void push(const NavigationMsg &msg) {
    std::unique_lock<std::mutex> lck(mtx_);
    queue_.push(msg);
    cv_.notify_one();
  }

  void wait(NavigationMsg &msg) {
    std::unique_lock<std::mutex> lck(mtx_);
    while (!queue_.size())
      cv_.wait(lck);
    msg = queue_.front();
    queue_.pop();
  }

  void remove() {
    std::unique_lock<std::mutex> lck(mtx_);
    while (queue_.size()) {
      queue_.pop();
    }
  }

  void remove(NavigationMsg &msg) {
    std::unique_lock<std::mutex> lck(mtx_);
    std::queue<NavigationMsg> tmp;
    std::swap(tmp, queue_);
    int type = msg.type;

    while (tmp.size()) {
      NavigationMsg tmp_msg = tmp.front();
      tmp.pop();
      if (type != tmp_msg.type) {
        queue_.push(tmp_msg);
      }
    }
  }

  size_t size() {
    std::unique_lock<std::mutex> lck(mtx_);
    return queue_.size();
  }

  void notify() {}

private:
  std::queue<NavigationMsg> queue_;
  std::mutex mtx_;
  std::condition_variable cv_;
};

class GlobalPathPlanner : public navigation_manager::PathPlanner {
public:
  GlobalPathPlanner(std::shared_ptr<NarrowPathPlanner> &narrow_path_planner,
                    std::shared_ptr<LocalPathPlanner> &local_path_planner,
                    std::shared_ptr<MannualMarker> &mannual_marker,
                    std::shared_ptr<NavPlanner> &algorithm,
                    std::shared_ptr<CostMap2DROS> &cost_map_generator,
                    std::shared_ptr<VirtualPathManager> &manager);

  ~GlobalPathPlanner();
  bool compute_p2p_path(bool use_start, geometry_msgs::msg::PoseStamped &start,
                        geometry_msgs::msg::PoseStamped &goal,
                        nav_msgs::msg::Path &path);

  uint64_t request_navigation(geometry_msgs::msg::PoseStamped &pose1,
                              geometry_msgs::msg::PoseStamped &pose2,
                              uint8_t type);
  uint64_t request_qrb_navigation(geometry_msgs::msg::PoseStamped &pose1,
                              point_2d &goal,
                              uint8_t type);

  bool request_stop_navigation();
  void register_navigation_callback(navigation_completed_func_t cb);
  void register_publish_real_path_callback(publish_real_path_func_t cb);
  void register_publish_backward_shape_path_callback(publish_local_path_func_t cb);
  void register_get_current_point_callback(get_current_point_func_t cb);

  void handle_amr_exception(bool exception) override;
  void handle_emergency(bool enter);
  void set_developer_mode(bool val);
  bool arrive_final_target_point_scope(point_2d &current_point,
                                       point_2d &final_point) override;

  void create_path_planner_thread(
      const std::vector<std::vector<point_2d>> &path_list) override;
  void timer_update() override;
  void ondemand_update(std::vector<point_2d> executing_path) override;
  bool start_path_navigation_without_narrow_area(
      std::vector<std::vector<point_2d>> &path_list) override;
  void start_path_navigation_include_narrow_area(
      std::vector<std::vector<point_2d>> &path_list) override;

  bool update_current_pose(Pose &pose);
  void set_global_path_update_flag(bool val);

  void finish_narrow_navigation() override;

private:
  /**
   * @desc Create a thread
   * @param thread_name the thread name
   */
  void create_path_planner_msg_thread(std::string thread_name);

  /**
   * @desc handle message form queue
   */
  static void *handle_message(void *arg);

  /**
   * @desc handle message form queue
   */
  void handle_message_inner();

  /**
   * @desc send msg to queue
   * @param msg the NavigationMsg object
   */
  void send_message(NavigationMsg &msg);

  void remove_requst_navigation_message(NavigationMsg &msg);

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

  bool is_valid_navigation_global_path(std::vector<point_2d> &path);

  std::string state_to_string(NavigationState state);

  void get_current_executing_path(std::vector<point_2d> &path);

  void print_navigation_global_path(vector<point_2d> path);

  void stop_publish_real_path();

  void publish_real_path(point_2d &point);

  void draw_real_path();

  void draw_global_path(std::vector<point_2d> &path);

  void draw_line(cv::Point start, cv::Point end, cv::Scalar color);

  void convert_to_image_point(double &x, double &y);

  void magnification(double &x, double &y);

  void generate_pose(double &x, double &y, double &z,
                     geometry_msgs::msg::PoseStamped &pose);

  bool confirm_base_block(point_2d &point);
  bool confirm_base_lost();
  double compute_path_distance(std::vector<point_2d> &path);
  uint32_t get_nearest_point_id(point_2d &point, std::vector<point_2d> &path);
  double compute_dist(point_2d &first_point, point_2d &second_point);
  bool base_moving(point_2d &p);
  bool is_nearby(point_2d &start, point_2d &goal);
  bool close_target_point(uint32_t current, uint32_t target);
  void reset_navigating_state();
  void break_emergency();
  void request_update_navigation();
  void update_navigation();
  double compute_max_backward_distance();
  void get_base_shape(double px, double py, double pth, double dist, vector<point_2d>& shape);
  void get_circle_shape(double px, double py, vector<point_2d>& shape);
  void get_rect_shape(double px, double py, double pth, double dist, vector<point_2d>& shape);
  void convert_coordinate_from_base_2_map(
       double x, double y, double px, double py, double pth, point_2d& p);
  void sample_base_shape_point(point_2d& start, point_2d& end, vector<point_2d>& shape);
  void compute_and_insert_point(vector<point_2d>& points);
  void compute_middle_point(point_2d& start, point_2d& end, point_2d& point);
  void insert_point(point_2d& point, vector<point_2d>& points, uint32_t index);
  uint32_t get_insert_index(vector<point_2d>& points, point_2d& point);
  bool is_same_position(point_2d& p1, point_2d& p2);
  void get_current_point2(point_2d& current_point);
  bool confirm_shape_invalid(
       vector<point_2d>& shape, nav_msgs::msg::OccupancyGrid& map, vector<coordinate>& debug);
  void publish_backward_shape_path(vector<point_2d>& shape);
  void convert_2d_point_from_world_map_to_cost_map(
       point_2d& point, double origin_x, double origin_y);
  bool get_cell_index(double px, double py, uint32_t width, uint32_t height,
       double resolution, uint32_t& cell_x, uint32_t& cell_y);
  bool is_obstacle(const int8_t value);
  void print_costmap(nav_msgs::msg::OccupancyGrid& map, vector<coordinate>& shape, uint32_t px, uint32_t py);
  bool is_shape(uint32_t i, uint32_t j, vector<coordinate>& shape, uint32_t px, uint32_t py);
  bool ondemand_update_again();
  bool confirm_navigation_timeout();
  bool is_time_for_update();
  bool confirm_goal_valid(point_2d &goal);

  MessageQueue queue_;

  pthread_t thread_;
  std::mutex msg_mutex_;
  std::mutex mutex_;
  uint64_t msg_id_ = 0;
  std::shared_ptr<std::thread> thread_handle_msg_;
  NavigationState current_state_ = NavigationState::IDLE;
  static GlobalPathPlanner *m_GlobalPathPlanner;
  point_2d start_point_;
  point_2d last_point_;
  std::vector<navigation_completed_func_t> navigation_cb_;
  publish_real_path_func_t publish_real_path_cb_;
  get_current_point_func_t get_current_point_cb_;
  publish_local_path_func_t publish_backward_shape_path_cb_;

  uint64_t current_navigation_msg_id_ = 0;
  bool executing_path_is_p2p_;
  bool executing_path_is_narrow_;
  char *thread_name_;
  std::vector<point_2d> real_path_;
  std::vector<point_2d> global_path_;
  cv::Mat src_;
  uint32_t magnification_;
  uint8_t nav_type_;
  bool arrived_goal;
  bool disable_global_path_update_;
  uint32_t base_stop_moving_duration_;
  uint32_t navigation_timeout_duration_;
  double global_path_distance_;
  bool emergency_;
  long last_time_;
  uint32_t sample_point_count_;
  std::shared_ptr<BinaryCostMap> binary_costmap_;
  std::shared_ptr<CostMap2DROS> cost_map_generator_;
  uint32_t update_global_path_count_;
  long last_update_time_out_of_path_;
  bool developer_mode_;
  std::shared_ptr<VirtualPathManager> manager_;
  bool ignore_adjusting_goal_angle_;
  rclcpp::Logger logger_{ rclcpp::get_logger("global_path_planner") };
};

} // namespace navigation_manager
} // namespace qrb

#endif // GLOBAL_PATH_PLANNER_HPP_
