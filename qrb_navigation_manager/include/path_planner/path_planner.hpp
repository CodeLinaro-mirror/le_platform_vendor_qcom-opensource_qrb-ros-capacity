/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_PATH_PLANNER
#define NAVIGATION_MANAGER_PATH_PLANNER

#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

#include "common/common.hpp"
#include "costmap/CostMap2DROS.h"
#include "dwa/binary_cost_map.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "marking_system/mannual_marker.hpp"
#include "path_planner/local_path_planner.hpp"
#include "path_planner/narrow_path_planner.hpp"
#include "navigation_algorithm/nav_planner.hpp"

using Pose = geometry_msgs::msg::PoseStamped;

namespace qrb
{
namespace navigation_manager
{

typedef std::function<void(std::vector<point_2d>& path)> publish_real_path_func_t;
typedef std::function<void(std::vector<point_2d>& path, double x, double y)> publish_global_path_func_t;
typedef std::function<void(nav_2d_msgs::msg::Twist2D& twist)> get_robot_velocity_func_t;

class PathPlanner
{
public:
  /**
   * @desc Handle amr exception when it happened
   */
  virtual void handle_amr_exception(bool exception) = 0;

  /**
   * @desc Check whether arrive to the final target point
   * @param current_point The current position of robot
   * @param final_point The final position of robot
   */
  virtual bool arrive_final_target_point_scope(point_2d& current_point, point_2d& final_point) = 0;

  const static int UPDATE_TYPE_TIMER = 102;
  const static int UPDATE_TYPE_DEMAND = 103;
  const double PI = M_PI;

  /**
   * @desc Update the current point when pose change
   * @param pose This is the input of the pose to change the point
   */
  bool update_current_pose(Pose& pose);
  void set_update_type(int type);

  void adjust_angle_before_navigation(std::vector<std::vector<point_2d>>& path_list);

  void adjust_angle(point_2d& first_point, point_2d& second_point);

  void adjust_odom_after_navigation(point_2d& final_point);

  bool change_mode(uint8_t mode);

  std::string mode_to_string(uint8_t mode);

  void register_publish_real_path_callback(publish_real_path_func_t cb);
  void register_publish_global_path_callback(publish_global_path_func_t cb);
  void register_get_robot_velocity_callback(get_robot_velocity_func_t cb);

  /**
   * @desc Constructor
   * @param thread_name The thread name, notice this length needs to be less than 15 bytes
   */
  PathPlanner(char* thread_name,
              std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
              std::shared_ptr<LocalPathPlanner>& local_path_planner,
              std::shared_ptr<MannualMarker>& manual_marker,
              std::shared_ptr<NavPlanner>& algorithm,
              std::shared_ptr<CostMap2DROS>& cost_map_generator);

  PathPlanner()
  {
  }

  virtual ~PathPlanner();

  const static int POSITION_MODE = 1;
  const static int VELOCITY_MODE = 0;

private:
  void get_lastest_point(point_2d& current_point);
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string target_frame_ = "map";
  std::string source_frame_ = "base_link";
  Pose source_pose_;
  Pose target_pose_;
  const double MAX_DISTANCE_TO_TARGET = 0.02;

  // record executing path is in narrow areas
  bool executing_path_is_p2p_;
  long timer_duration_;
  std::mutex timer_mtx_;
  std::condition_variable timer_cv_;
  rclcpp::Logger logger_{ rclcpp::get_logger("path_planner") };

protected:

  double origin_x;
  double origin_y;

  publish_real_path_func_t publish_real_path_cb_;
  publish_global_path_func_t publish_global_path_cb_;
  get_robot_velocity_func_t get_robot_velocity_cb_;

  std::shared_ptr<NavPlanner> algorithm_;
  std::shared_ptr<CostMap2DROS> cost_map_generator_;
  std::shared_ptr<MannualMarker> manual_marker_;
  std::mutex execution_mtx_;
  std::mutex ondemand_mtx_;
  std::condition_variable execution_cv_;

  // The accuracy of determining whether a certain point has been reached
  const double POSITION_TOLERANCE = 0.1;

  // The accuracy of determining whether a certain angle has been reached
  const double ANGLE_TOLERANCE = 0.1;

  // The accuracy of determining whether it is out of range
  const double PATH_DISTANCE_TOLERANCE = 0.5;

  // The accuracy of determining whether it is need to update it again
  const int MINI_UPDATE_INTERVAL = 10;

  char* thread_name;

  // Check if it is doing path planner
  bool is_doing_path_planner;

  void destroy_timer();

  /**
   * @desc Update the current point
   * @param point This is the current point
   */
  void update_current_point(const point_2d point);

  void convert_costmap_to_binary_map();  // TODO

  /**
   * @desc calculate the distance between start_point and end_point
   * @param start_point This is the start point in the calculation
   * @param end_point This is the end point in the calculation
   */
  double point_distance(point_2d start_point, point_2d end_point);
  bool is_demand_to_update();

  void get_current_point(point_2d& point);
  void get_final_point(point_2d& point);
  int get_path_update_duration();
  int get_update_type();

  void set_timer(long duration);

  std::shared_ptr<NarrowPathPlanner> narrow_path_planner_;
  std::shared_ptr<LocalPathPlanner> local_path_planner_;

  std::shared_ptr<std::thread> thread_timer_;
  std::shared_ptr<std::thread> thread_path_navigation_;

  // record the last demand update time for no update too frequent
  long last_demand_update_time_;

  // update type will be UPDATE_TYPE_TIMER/UPDATE_TYPE_DEMAND
  int update_type_;

  // binary map boundary
  int threshold_;

  // record robotic 's current point
  point_2d current_point_;

  // record robotic 's final goal point
  point_2d final_point_;

  // control thread 's running status
  bool thread_running_;

  // List to be executed after categorizing and organizing the record path
  std::vector<std::vector<point_2d>> execute_path_list_;

  // record robotic 's path end point
  point_2d path_end_point_;

  // record executing path index when passing through narrow areas
  uint32_t path_execute_index_;

  virtual void create_path_planner_thread(const std::vector<std::vector<point_2d>>& path_list){};
  virtual void timer_update() = 0;
  virtual void ondemand_update(std::vector<point_2d> executing_path, int index) = 0;
  virtual bool
  start_path_navigation_without_narrow_area(std::vector<std::vector<point_2d>>& path_list) = 0;
  /**
   * @desc start navigation include narrow area
   * @param path_list This is the list which need to be executed
   */
  virtual void
  start_path_navigation_include_narrow_area(std::vector<std::vector<point_2d>>& path_list){};

  virtual void finish_narrow_navigation() = 0;

  void destroy_path_planner_thread();

  void execute_segement_navigation(
    std::vector<point_2d> path, bool& p2p_navigating, bool& narrow_navigating);

  /**
   * @desc stop local_path_planner / narrow_path_planner 's navigation
   */
  void stop_navigation();

  void notify_current_path_navigation_completed();
  void wait_for_current_path_navigation_finished();
  void acquire_ondemand_lock();
  void release_ondemand_lock();
  void set_executing_path_is_p2p();
  void set_executing_path_is_narrow();

  void map_update_to_algorithm();

  void publish_follow_path(std::vector<point_2d>& path);

  /**
   * @desc Get a navigation path between start point and end point
   * @param start_point The start point in the path
   * @param end_point The end point in the path
   */
  std::vector<point_2d> get_navigation_global_path(point_2d& start_point, point_2d& end_point);

  /**
   * @desc check whether arrived path end point
   * @param current_point This is the current point of robot
   * @param executing_path This is the executing path of robot
   */
  bool arrive_path_end_point(point_2d& current_point, std::vector<point_2d>& executing_path);

  /**
   * @desc convert pose to 2d point
   * @param pose This is the input pose
   * @param point This is the output point
   */
  void convert_pose_to_2d_point(Pose pose, point_2d& point);

  void convert_2d_point_from_world_map_to_cost_map(point_2d& point);

  void convert_2d_point_from_world_map_to_cost_map(narrow_info& info);

  void deep_copy(narrow_info& src, narrow_info& des);

  /**
   * @desc Get a navigation path list after claasification
   * @param point_list This is the input of the point list which need path classification
   * @param path_list This is the output of the list after path classification
   */
  void path_classification(std::vector<point_2d>& point_list,
                           std::vector<std::vector<point_2d>>& path_list);

  /**
   * @desc check whether it is far away from the executing path
   * @param current_point This is the input current point
   * @param current_path This is the input current executing path
   * @param next_point_index This is the output of the next point index in current executing path
   */
  bool is_out_of_path_range(point_2d& current_point, std::vector<point_2d>& current_path,
                            int& next_point_index);

  void convert_constmap_to_binary_map(nav_msgs::msg::OccupancyGrid& global_map,
                                      std::shared_ptr<BinaryCostMap> costmap);
  uint8_t binarization(const int8_t value);

  //test code
  void save_global_map(nav_msgs::msg::OccupancyGrid& global_map);

  bool confirm_goal_valid(point_2d& goal);

};

}  // namespace navigation_manager
}  // namespace qrb
#endif