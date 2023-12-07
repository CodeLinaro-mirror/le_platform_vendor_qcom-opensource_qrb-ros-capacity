/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/path_planner.hpp"

#include <pthread.h>


#include <iostream>

namespace navigator
{
PathPlanner::PathPlanner(char* thread_name, std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                         std::shared_ptr<LocalPathPlanner>& local_path_planner,
                         std::shared_ptr<MannualMarker>& manual_marker,
                         std::shared_ptr<NavPlanner>& algorithm,
                         std::shared_ptr<PathPublisher>& pub,
                         std::shared_ptr<CostMap2DROS>& cost_map_generator)
  : thread_name(thread_name)
  , narrow_path_planner_(narrow_path_planner)
  , local_path_planner_(local_path_planner)
  , manual_marker_(manual_marker)
  , algorithm_(algorithm)
  , pub_(pub)
  , cost_map_generator_(cost_map_generator)
  , update_type_(UPDATE_TYPE_TIMER)
{
}

PathPlanner::~PathPlanner()
{
}

void PathPlanner::stop_navigation()
{
}

void PathPlanner::set_update_type(int type)
{
  update_type_ = type;
}

bool PathPlanner::update_current_pose()
{
  return false;
}

void PathPlanner::destroy_path_planner_thread()
{

}

std::vector<point_2d> PathPlanner::get_navigation_global_path(point_2d& start_point,
                                                              point_2d& end_point)
{
  std::vector<point_2d> tmp_point_list;
  return tmp_point_list;
}

void PathPlanner::publish_follow_path(std::vector<point_2d>& path)
{
}

void PathPlanner::map_update_to_algorithm()
{
}

void PathPlanner::path_classification(std::vector<point_2d>& point_list,
                                      std::vector<std::vector<point_2d>>& path_list)
{
}

int PathPlanner::get_update_type()
{
  return update_type_;
}

void PathPlanner::update_current_point(const point_2d point)
{
}

void PathPlanner::notify_current_path_navigation_completed()
{
}

void PathPlanner::wait_for_current_path_navigation_finished()
{
}

void PathPlanner::acquire_ondemand_lock()
{
}

void PathPlanner::release_ondemand_lock()
{
}

void PathPlanner::convert_pose_to_2d_point(Pose pose, point_2d& point)
{
}

void PathPlanner::convert_2d_point_from_world_map_to_cost_map(point_2d& point)
{
}


bool PathPlanner::is_out_of_path_range(point_2d& current_point, std::vector<point_2d>& current_path,
                                       int& next_point_index)
{
  return true;
}

double PathPlanner::point_distance(point_2d start_point, point_2d end_point)
{
  return fabs(start_point.x - end_point.x) + fabs(start_point.y - end_point.y);
}

void PathPlanner::get_current_point(point_2d& point)
{
}

void PathPlanner::get_final_point(point_2d& point)
{
}

int PathPlanner::get_path_update_duration()
{
  return MINI_UPDATE_INTERVAL;
}

// aviod ondemand update too frequently
bool PathPlanner::is_demand_to_update()
{
  return update_type_ == UPDATE_TYPE_DEMAND;
}

bool PathPlanner::arrive_path_end_point(point_2d& current_point,
                                        std::vector<point_2d>& executing_path)
{
  return false;
}

void PathPlanner::set_timer(long duration)
{
}

void PathPlanner::destroy_timer()
{
}

void PathPlanner::convert_constmap_to_binary_map(
                                                 std::shared_ptr<BinaryCostMap> costmap)
{
}

uint8_t PathPlanner::binarization(const int8_t value)
{
}

void PathPlanner::set_executing_path_is_p2p()
{
  executing_path_is_p2p_ = true;
}

void PathPlanner::execute_segement_navigation(std::vector<point_2d> path, bool & execution_is_p2p)
{
}
void PathPlanner::save_global_map()
{
}
}  // namespace navigator
