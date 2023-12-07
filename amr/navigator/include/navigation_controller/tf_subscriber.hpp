/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef TF_SUBSCRIBER_NODE_HPP_
#define TF_SUBSCRIBER_NODE_HPP_

#include <string>

#include "navigation_controller/follow_path_action_server.hpp"
#include "navigation_controller/navigation_action_server.hpp"


namespace navigator
{
// TODO
// get the pose of radar in the robot, susggest use config file
// use TransformListener to get TF to convert the post of robot in map;
class TFSubscriber
{
public:
  TFSubscriber(std::shared_ptr<FollowPathActionServer>& folloa_path,
               std::shared_ptr<NavigationActionServer>& navigation);

  ~TFSubscriber();

  Pose get_current_pose();

private:
  void init_subscriber();

  void convert_tf_to_pose();

  void update_amr_pose();

  std::shared_ptr<FollowPathActionServer> follow_path_server_;
  std::shared_ptr<NavigationActionServer> navigation_server_;

  std::string target_frame_ = "map";
  std::string source_frame_ = "base_link";
  std::mutex mtx_;
};

}  // namespace navigator
#endif  // TF_SUBSCRIBER_NODE_HPP_