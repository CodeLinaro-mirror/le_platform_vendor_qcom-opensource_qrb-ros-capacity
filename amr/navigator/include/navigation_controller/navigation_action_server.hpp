/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_ACTION_SERVER_NODE_HPP_
#define NAVIGATION_ACTION_SERVER_NODE_HPP_

#include <mutex>


#include "path_planner/global_path_planner.hpp"


namespace navigator
{
class NavigationActionServer
{
public:
  NavigationActionServer(
    std::shared_ptr<GlobalPathPlanner> & planner
  );

  ~NavigationActionServer();

  void update_current_pose();

private:
  void init_server();

  void parse_goal_to_pose();

  bool is_pose_changed(Pose pose);

  void receive_navigation_callback(uint64_t request_id, bool result);

  void receive_rviz_goal();

  std::shared_ptr<GoalHandleNavigate> server_global_handle_;
  std::shared_ptr<GlobalPathPlanner> global_path_planner_;

  navigator::navigation_completed_func_t navigation_callback_;

};

}  // namespace navigator

#endif  // NAVIGATION_ACTION_SERVER_NODE_HPP_