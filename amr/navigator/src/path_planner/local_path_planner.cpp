/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "local_path_planner.hpp"
#include "common/common.hpp"
#include "odom_subscriber.hpp"
#include "unistd.h"

#include <pthread.h>

namespace navigator
{
LocalPathPlanner::LocalPathPlanner(std::shared_ptr<OdomSubscriber>& odom_sub,
  std::shared_ptr<TwistPublisher>& publisher,
  std::shared_ptr<PathPublisher>& pub,
  std::shared_ptr<CostMap2DROS>& cost_map_generator)
  : odom_sub_(odom_sub),
    publisher_(publisher),
    local_path_pub_(pub),
    cost_map_generator_(cost_map_generator)
{
  threshold_ = 100;
}

LocalPathPlanner::~LocalPathPlanner()
{
}

void LocalPathPlanner::start_p2p_path_navigation(std::vector<nav_2d_path_t>& path)
{
}

void LocalPathPlanner::start_p2p_path_navigation(std::vector<point_2d>& path)
{
}

void LocalPathPlanner::stop_p2p_path_navigation()
{
}

void LocalPathPlanner::update_global_path(std::vector<nav_2d_path_t>& p2p_global_path)
{
}

void LocalPathPlanner::update_current_point(point_2d current_point)
{
}

void LocalPathPlanner::pause_move()
{
}

void LocalPathPlanner::create_path_planner_thread()
{
}

void LocalPathPlanner::local_path_planner_function(void* arg)
{
}

void LocalPathPlanner::get_local_costmap()
{
}

void LocalPathPlanner::convert_world_map_path_to_cost_map_path(
                 std::vector<point_2d>& global_path, std::vector<point_2d>& local_path)
{
}

void LocalPathPlanner::convert_2d_point_from_world_map_to_cost_map(
    point_2d& point, double origin_x, double origin_y)
{
}


void LocalPathPlanner::acquire_ondemand_lock()
{
}

void LocalPathPlanner::release_ondemand_lock()
{
}

void LocalPathPlanner::acquire_timer_lock()
{
}

void LocalPathPlanner::release_timer_lock()
{
}

void LocalPathPlanner::convert_costmap_to_binary_map(
                              LocalPathPlanner* p,
                              std::shared_ptr<BinaryCostMap> costmap)
{
}

void LocalPathPlanner::print_binary_map(std::shared_ptr<BinaryCostMap> costmap)
{
}

void LocalPathPlanner::print_cost_map()
{
}

void LocalPathPlanner::destory_path_planner_thread()
{

}

void LocalPathPlanner::set_global_path(std::vector<nav_2d_path_t>& p2p_global_path)
{
  p2p_path_ = p2p_global_path;
}

void LocalPathPlanner::create_stop_twist_object()
{

}

void LocalPathPlanner::create_pause_twist_object()
{

}

void LocalPathPlanner::publish_twist(LocalPathPlanner* p)
{
}

void LocalPathPlanner::publish_twist()
{
}

void LocalPathPlanner::get_robot_velocity(Eigen::Vector3f& robot_vel)
{
}

void LocalPathPlanner::get_current_point(point_2d& point)
{
}

uint8_t LocalPathPlanner::binarization(const int8_t value)
{
}

void LocalPathPlanner::compute_velocity(
                       LocalPathPlanner* p,
                       std::shared_ptr<BinaryCostMap> costmap)
{
}

void LocalPathPlanner::publish_local_path(Trajectory& traj)
{
}

}  // namespace navigator
