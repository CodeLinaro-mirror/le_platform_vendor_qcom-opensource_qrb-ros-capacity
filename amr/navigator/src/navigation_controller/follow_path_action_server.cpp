/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/follow_path_action_server.hpp"

constexpr char const* node_name = "follow_path_action_server";
constexpr char const* action_name = "followpath";

namespace navigator
{
FollowPathActionServer::FollowPathActionServer(std::shared_ptr<FollowPathPlanner> & planner)
  : follow_path_planner_(planner)
{
}

FollowPathActionServer::~FollowPathActionServer()
{
}

void FollowPathActionServer::init_server()
{
}


void FollowPathActionServer::update_current_pose()
{
}

bool FollowPathActionServer::is_pose_changed()
{
  bool is_changed = true;

  return is_changed;
}

}  // namespace navigator