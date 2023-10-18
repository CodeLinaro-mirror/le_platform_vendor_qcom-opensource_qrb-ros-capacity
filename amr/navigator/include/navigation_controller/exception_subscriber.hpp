/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_EXCEPTION_SUBSCRIBER_NODE_HPP_
#define NAVIGATION_EXCEPTION_SUBSCRIBER_NODE_HPP_

#include "amr_interfaces/msg/exception.hpp"
#include "path_planner/global_path_planner.hpp"
#include "path_planner/follow_path_planner.hpp"

using Exception = amr_interfaces::msg::Exception;


namespace navigator
{
class ExceptionSubscriber
{
public:
  ExceptionSubscriber(
    std::shared_ptr<GlobalPathPlanner> & global_path_planner,
    std::shared_ptr<FollowPathPlanner> & follow_path_planner
  );

  ~ExceptionSubscriber();

private:
  void init_subscriber();

  void topic_callback(const Exception::SharedPtr msg);

  std::shared_ptr<GlobalPathPlanner> global_path_planner_;
  std::shared_ptr<FollowPathPlanner> follow_path_planner_;
};

}  // namespace navigator

#endif  // NAVIGATION_EXCEPTION_SUBSCRIBER_NODE_HPP_