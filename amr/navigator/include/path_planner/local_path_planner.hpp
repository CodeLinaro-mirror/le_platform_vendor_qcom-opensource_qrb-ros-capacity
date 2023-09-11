/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_LOCAL_PATH_PLANNER_HPP_
#define NAVIGATOR_LOCAL_PATH_PLANNER_HPP_

#include <vector>

#include "binary_cost_map.hpp"
#include "dwa_planner.hpp"
#include "dwa_util.hpp"
#include "odom_subscriber.hpp"
#include "twist_publisher.hpp"
#include "path_planner/path_publisher.hpp"
#include "costmap/CostMap2DROS.h"

namespace navigator
{
enum class Navigation_Type
{
  P2P = 1,
  FollowPath = 2
};

/**
 * @class navigator::LocalPathPlanner
 * @desc Navigate with local cost map
 * data
 */
class LocalPathPlanner
{
public:
  /**
   * @desc A constructor for navigator::LocalPathPlanner
   */
  LocalPathPlanner(std::shared_ptr<OdomSubscriber>& odom_sub,
         std::shared_ptr<TwistPublisher>& publisher,
         std::shared_ptr<PathPublisher>& pub,
         std::shared_ptr<CostMap2DROS>& cost_map_generator);


  /**
   * @desc A destructor for navigator::LocalPathPlanner class
   */
  ~LocalPathPlanner();

  /**
   * @desc start a p2p path navigation
   * @param p2p_path The navigation path
   */
  void start_p2p_path_navigation(std::vector<nav_2d_path_t>& path);

  /**
   * @desc start a p2p path navigation
   * @param path The path is a collection of points in follow path
   */
  void start_p2p_path_navigation(std::vector<point_2d>& path);

  /**
   * @desc Stop the p2p path navigation
   */
  void stop_p2p_path_navigation();

  /**
   * @desc Pause AMR moving
   */
  void pause_move();

  /**
   * @desc Update the position of ARM
   * @param current_point The current position of AMR
   */
  void update_current_point(point_2d current_point);

  /**
   * @desc Update the global navigation path
   * @param p2p_global_path New global navigation path
   */
  void update_global_path(std::vector<nav_2d_path_t>& p2p_global_path);

  const std::string LOCAL_PATH_PLANNER = "local_planner";  // Thread for planning local path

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
  void local_path_planner_function(void*);

  /**
   * @desc Create a twist that can pause the AMR
   */
  void create_pause_twist_object();

  /**
   * @desc This is similar with create_pause_twist_object
   */
  void create_stop_twist_object();

  /**
   * @desc Set the global path
   * @param p2p_global_path New global navigation path
   */
  void set_global_path(std::vector<nav_2d_path_t>& p2p_global_path);

  /**
   * @desc This is similar with create_pause_twist_object
   */
  void convert_costmap_to_binary_map(
                    LocalPathPlanner* p,
                    std::shared_ptr<BinaryCostMap> costmap);

  /**
   * @desc Compute the drive velocity through DWA
   * @param costmap the cost map for DWA algorithm
   */
  void compute_velocity(LocalPathPlanner* p, std::shared_ptr<BinaryCostMap> costmap);

  /**
   * @desc Sent twist to RobotController
   */
  void publish_twist(LocalPathPlanner* p);

  void publish_twist();

  /**
   * @desc Get the current velocity of ARM
   */
  void get_robot_velocity();

  /**
   * @desc Get the current position of ARM
   * @param point The current position, including x,y coordinate and angle
   */
  void get_current_point(point_2d& point);

  uint8_t binarization(const int8_t value);

  void get_local_costmap();

  void convert_world_map_path_to_cost_map_path(
                 std::vector<point_2d>& global_path, std::vector<point_2d>& local_path);

  void convert_2d_point_from_world_map_to_cost_map(
                 point_2d& point, double origin_x, double origin_y);

  void publish_local_path(Trajectory& traj);

  void print_binary_map(std::shared_ptr<BinaryCostMap> costmap);
  void print_cost_map();

  std::mutex ondemand_mtx_;
  std::mutex timer_mtx_;

  std::shared_ptr<BinaryCostMap> binary_costmap_;
  std::vector<nav_2d_path_t> p2p_path_;
  std::vector<point_2d> world_map_global_path_;
  std::vector<point_2d> cost_map_global_path_;
  uint8_t current_path_type_;
  std::shared_ptr<std::thread> local_path_planner_thread_;
  DWAUtil dwa_util_;
  std::shared_ptr<DWAPlanner> dwa_planner_;
  std::shared_ptr<OdomSubscriber> odom_sub_;

  std::shared_ptr<TwistPublisher> publisher_;
  std::shared_ptr<PathPublisher> local_path_pub_;
  std::shared_ptr<CostMap2DROS>& cost_map_generator_;

  point_2d current_point_;
  std::mutex mtx_;
  int8_t threshold_;

  bool running_;

};
}  // namespace navigator
#endif  // NAVIGATOR_PATH_PLANNER_HPP_
