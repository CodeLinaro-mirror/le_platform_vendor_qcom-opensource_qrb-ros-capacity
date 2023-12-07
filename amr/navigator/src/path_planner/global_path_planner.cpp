/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/global_path_planner.hpp"

namespace navigator
{
GlobalPathPlanner* GlobalPathPlanner::m_GlobalPathPlanner;

GlobalPathPlanner::GlobalPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                                     std::shared_ptr<LocalPathPlanner>& local_path_planner,
                                     std::shared_ptr<MannualMarker>& mannual_marker,
                                     std::shared_ptr<NavPlanner> & algorithm,
                                     std::shared_ptr<CostMap2DROS>& cost_map_generator,
                                     std::shared_ptr<PathPublisher>& pub)
  : PathPlanner((char*)"global_path", narrow_path_planner, local_path_planner, mannual_marker,
                algorithm, pub, cost_map_generator)
{
}

GlobalPathPlanner::~GlobalPathPlanner()
{
}

bool GlobalPathPlanner::update_current_pose()
{
  return false;
}

uint64_t GlobalPathPlanner::request_navigation()
{
  return 0;
}

bool GlobalPathPlanner::request_stop_navigation()
{
  return true;
}

void GlobalPathPlanner::handle_amr_exception()
{

}

bool GlobalPathPlanner::start_path_navigation_without_narrow_area(
    std::vector<std::vector<point_2d>>& path_list)
{

  return true;
}

void GlobalPathPlanner::start_path_navigation_include_narrow_area(
    const std::vector<std::vector<point_2d>>& path_list)
{

}

uint32_t GlobalPathPlanner::get_path_update_duration()
{
  return MINI_UPDATE_INTERVAL;
}

uint64_t GlobalPathPlanner::create_message_id()
{
  int id = ++msg_id_;
  return id;
}

void GlobalPathPlanner::create_path_planner_msg_thread(std::string thread_name)
{
}

void* GlobalPathPlanner::handle_message(void* arg)
{
}

void GlobalPathPlanner::send_message(NavigationMsg msg)
{
}

void GlobalPathPlanner::handle_message_inner()
{
}

void GlobalPathPlanner::update_state(NavigationMsg msg)
{
}

void GlobalPathPlanner::stop_global_path_navigation()
{

}

void GlobalPathPlanner::enter_state(NavigationState state)
{

}

void GlobalPathPlanner::planning_path()
{
}

bool GlobalPathPlanner::deviation_from_path(point_2d point)
{
  return false;
}

void GlobalPathPlanner::register_navigation_callback(navigation_completed_func_t cb)
{
}

void GlobalPathPlanner::notify_current_path_navigation_complete(bool is_arrive_target)
{
}

bool GlobalPathPlanner::is_valid_navigation_global_path(std::vector<point_2d>& path)
{
  return false;
}

void GlobalPathPlanner::timer_update()
{
}

void GlobalPathPlanner::ondemand_update(std::vector<point_2d> executing_path, int index)
{
}

bool GlobalPathPlanner::arrive_final_target_point_scope(point_2d& current_point,
                                                        point_2d& final_point)
{
  return false;
}

void GlobalPathPlanner::get_current_executing_path(std::vector<point_2d>& path)
{
}

void GlobalPathPlanner::create_path_planner_thread(const std::vector<std::vector<point_2d>>& path_list)
{
}

std::string GlobalPathPlanner::state_to_string(NavigationState state)
{
  std::string state_str;
  return state_str;
}

void GlobalPathPlanner::print_navigation_global_path(vector<point_2d> path)
{
}
}  // namespace navigator