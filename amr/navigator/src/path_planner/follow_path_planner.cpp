/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/follow_path_planner.hpp"

#include <cmath>
#include <memory>


namespace navigator
{
FollowPathPlanner::FollowPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                                     std::shared_ptr<LocalPathPlanner>& local_path_planner,
                                     std::shared_ptr<MannualMarker>& manual_marker,
                                     std::shared_ptr<NavPlanner>& algorithm,
                                     std::shared_ptr<CostMap2DROS>& cost_map_generator,
                                     std::shared_ptr<PathPublisher>& pub)
  : PathPlanner((char*)"follow_path", narrow_path_planner, local_path_planner, manual_marker,
                algorithm, pub, cost_map_generator)
{
}

FollowPathPlanner::~FollowPathPlanner()
{
}

void FollowPathPlanner::request_stop_navigation()
{
}

bool FollowPathPlanner::request_follow_path(Path path, int type)
{

  return true;
}

void FollowPathPlanner::start_path_navigation_without_p2p(const std::vector<point_2d>& point_list)
{

}

void FollowPathPlanner::handle_amr_exception()
{

}

bool FollowPathPlanner::arrive_final_target_point_scope(point_2d& current_point,
                                                        point_2d& final_point)
{
  return false;
}

void FollowPathPlanner::ondemand_update(std::vector<point_2d> executing_path, int index)
{
}

void FollowPathPlanner::timer_update()
{
}

bool FollowPathPlanner::start_path_navigation_without_narrow_area(
    std::vector<std::vector<point_2d>>& path_list)
{
  return true;
}

void FollowPathPlanner::get_point_array(Path path, std::vector<point_2d>& points, int& point_size)
{
}

void FollowPathPlanner::start_path_navigation_include_narrow_area(
    const std::vector<std::vector<point_2d>>& path_list)
{
}

void FollowPathPlanner::create_path_planner_thread(
    const std::vector<std::vector<point_2d>>& path_list)
{
}

void FollowPathPlanner::get_current_executing_path(std::vector<point_2d>& path)
{
}

}  // namespace navigator
