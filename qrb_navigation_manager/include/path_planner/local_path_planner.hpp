/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_LOCAL_PATH_PLANNER_HPP_
#define NAVIGATION_MANAGER_LOCAL_PATH_PLANNER_HPP_

#include <vector>

#include "binary_cost_map.hpp"
#include "dwa_planner.hpp"
#include "dwa_util.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_2d_msgs/msg/twist2_d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "costmap/CostMap2DROS.h"

#define LAST_POINT_THRESHOLD 5
#define STARTING_POINT_THRESHOLD 5

namespace qrb {
namespace navigation_manager {
typedef std::function<void(std::vector<point_2d> &path, double x, double y)>
    publish_local_path_func_t;
typedef std::function<void(geometry_msgs::msg::Twist &velocity)>
    publish_twist_func_t;
typedef std::function<void(nav_2d_msgs::msg::Twist2D &velocity)>
    get_robot_velocity_func_t;

enum class Navigation_Type {
  P2P_ANGLE_ASTAR = 1, // global path from angle a star algorithm
  P2P = 2,             // global path from a star algorithm or follow path
  AE = 3,
};

/**
 * @class navigation_manager::LocalPathPlanner
 * @desc Navigate with local cost map
 * data
 */
class LocalPathPlanner {
public:
  /**
   * @desc A constructor for navigation_manager::LocalPathPlanner
   */
  LocalPathPlanner(std::shared_ptr<CostMap2DROS> &cost_map_generator);

  /**
   * @desc A destructor for navigation_manager::LocalPathPlanner class
   */
  ~LocalPathPlanner();

  /**
   * @desc start a p2p path navigation
   * @param p2p_path The navigation path
   */
  void start_p2p_path_navigation(std::vector<nav_2d_path_t> &path);

  /**
   * @desc start a p2p path navigation
   * @param path The path is a collection of points in follow path
   */
  void start_p2p_path_navigation(std::vector<point_2d> &path);

  /**
   * @desc Stop the p2p path navigation
   */
  void stop_p2p_path_navigation();

  /**
   * @desc Pause AMR moving
   */
  void pause_move();

  /**
   * @desc Stop AMR moving
   */
  void stop_moving();

  /**
   * @desc Update the position of ARM
   * @param current_point The current position of AMR
   */
  void update_current_point(point_2d current_point);

  /**
   * @desc Update the global navigation path
   * @param p2p_global_path New global navigation path
   */
  void update_global_path(std::vector<nav_2d_path_t> &p2p_global_path);

  void register_publish_local_path_callback(publish_local_path_func_t cb);
  void register_publish_local_shape_path_callback(publish_local_path_func_t cb);
  void register_publish_twist_callback(publish_twist_func_t cb);
  void register_get_robot_velocity_callback(get_robot_velocity_func_t cb);

  const std::string LOCAL_PATH_PLANNER =
      "local_planner"; // Thread for planning local path

protected:
  publish_local_path_func_t publish_local_path_cb_;
  publish_local_path_func_t publish_local_shape_path_cb_;
  publish_twist_func_t publish_twist_cb_;
  get_robot_velocity_func_t get_robot_velocity_cb_;

  // std::shared_ptr<OdomSubscriber> odom_sub_;

private:
  /**
   * @desc Acquire ondemand lock to ensure thread safety for path update data
   */
  void acquire_ondemand_lock();

  /**
   * @desc Acquire timer lock to ensure thread safety for path update data
   */
  void acquire_timer_lock();

  /**
   * @desc Release ondemand lock
   */
  void release_ondemand_lock();

  /**
   * @desc Release timer lock
   */
  void release_timer_lock();

  /**
   * @desc Create a sub thread to start local path navigation
   */
  void create_path_planner_thread();

  /**
   * @desc Destroy the local path navigation thread
   */
  void destory_path_planner_thread();

  /**
   * @desc The entry of local path navigation thread
   */
  void local_path_planner_function(void *);

  /**
   * @desc Create a twist that can pause the AMR
   * @param twist The velocity of the AMR, including linear velocity and angular
   * velocity
   */
  void create_pause_twist_object(geometry_msgs::msg::Twist &twist);

  /**
   * @desc This is similar with create_pause_twist_object
   * @param param twist The velocity of AMR
   */
  void create_stop_twist_object(geometry_msgs::msg::Twist &twist);

  /**
   * @desc Set the global path
   * @param p2p_global_path New global navigation path
   */
  void set_global_path(std::vector<nav_2d_path_t> &p2p_global_path);

  /**
   * @desc This is similar with create_pause_twist_object
   * @param param twist The velocity of AMR
   */
  void convert_costmap_to_binary_map(LocalPathPlanner *p,
                                     nav_msgs::msg::OccupancyGrid &map,
                                     std::shared_ptr<BinaryCostMap> costmap);

  /**
   * @desc Compute the drive velocity through DWA
   * @param costmap the cost map for DWA algorithm
   * @param twist The drived velocity of AMR
   */
  void compute_velocity(LocalPathPlanner *p,
                        std::shared_ptr<BinaryCostMap> costmap,
                        geometry_msgs::msg::Twist &twist);

  /**
   * @desc Sent twist to RobotController
   * @param twist The drived velocity of AMR
   */
  void publish_twist(LocalPathPlanner *p, geometry_msgs::msg::Twist &twist);

  void publish_twist(geometry_msgs::msg::Twist &twist);

  /**
   * @desc Get the current velocity of ARM
   * @param robot_vel The current velocity, including x,y linear velocity and
   * auglar velocity
   */
  void get_robot_velocity(Eigen::Vector3f &robot_vel);

  /**
   * @desc Get the current position of ARM
   * @param point The current position, including x,y coordinate and angle
   */
  void get_current_point(point_2d &point);
  void get_world_map_current_point(point_2d &point);

  uint8_t binarization(const int8_t value);

  void get_local_costmap(nav_msgs::msg::OccupancyGrid &map);

  void
  convert_world_map_path_to_cost_map_path(std::vector<point_2d> &global_path);

  void convert_2d_point_from_world_map_to_cost_map(point_2d &point,
                                                   double origin_x,
                                                   double origin_y);

  void publish_local_path(Trajectory &traj);

  void publish_local_shape_path(Trajectory &traj);

  void print_binary_map(std::shared_ptr<BinaryCostMap> costmap);
  void print_cost_map(nav_msgs::msg::OccupancyGrid map);

  bool is_low_speed(point_2d &point, std::vector<point_2d> &path);
  double compute_dist(point_2d &first_point, point_2d &second_point);
  bool confirm_base_block(point_2d &point);
  bool base_moving(point_2d &p);

  std::mutex ondemand_mtx_;
  std::mutex timer_mtx_;

  std::shared_ptr<nav_msgs::msg::OccupancyGrid> map_;
  std::shared_ptr<BinaryCostMap> binary_costmap_;
  std::vector<nav_2d_path_t> p2p_path_by_angle_astar_;
  std::vector<point_2d> world_map_global_path_;
  std::vector<point_2d> cost_map_global_path_;
  uint8_t current_path_type_;
  std::shared_ptr<std::thread> local_path_planner_thread_;
  DWAUtil dwa_util_;
  std::shared_ptr<DWAPlanner> dwa_planner_;
  std::shared_ptr<CostMap2DROS> &cost_map_generator_;

  point_2d current_point_;
  point_2d world_map_current_point_;
  std::mutex mtx_;
  int8_t threshold_;

  bool running_;
  uint32_t base_stop_moving_duration_;
  point_2d last_point_;

  rclcpp::Logger logger_{rclcpp::get_logger("local_path_planner")};
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_PATH_PLANNER_HPP_
