/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef FOLLOW_PATH_ACTION_SERVER_NODE_HPP_
#define FOLLOW_PATH_ACTION_SERVER_NODE_HPP_

#include "path_planner/follow_path_planner.hpp"



namespace navigator
{
class FollowPathActionServer
{
public:
  FollowPathActionServer(std::shared_ptr<FollowPathPlanner> & planner);

  ~FollowPathActionServer();

  void update_current_pose();

private:
  void init_server();
  bool is_pose_changed();

  std::shared_ptr<FollowPathPlanner> follow_path_planner_;

};

}  // namespace navigator

#endif  // FOLLOW_PATH_ACTION_SERVER_NODE_HPP_