/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/navigation_action_server.hpp"

constexpr char const* node_name = "navigation_action_server";
constexpr char const* action_name = "p2p";

namespace navigator
{
NavigationActionServer::NavigationActionServer(
  std::shared_ptr<GlobalPathPlanner> & planner
  ) : global_path_planner_(planner)
{

}

NavigationActionServer::~NavigationActionServer()
{
}

void NavigationActionServer::init_server()
{
}

void NavigationActionServer::parse_goal_to_pose()
{
}

void NavigationActionServer::update_current_pose(Pose pose)
{
}

bool NavigationActionServer::is_pose_changed(Pose pose)
{
  bool is_changed = true;
  return is_changed;
}

void NavigationActionServer::receive_navigation_callback(uint64_t request_id, bool result)
{
}

void NavigationActionServer::receive_rviz_goal()
{
}

}  // namespace navigator