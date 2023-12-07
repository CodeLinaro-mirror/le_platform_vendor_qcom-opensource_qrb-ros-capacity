/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/exception_subscriber.hpp"

constexpr char const* node_name = "navigation_exception_sub";
constexpr char const* topic_name = "exception";

namespace navigator
{


ExceptionSubscriber::ExceptionSubscriber(std::shared_ptr<GlobalPathPlanner> & global_path_planner,
                                         std::shared_ptr<FollowPathPlanner> & follow_path_planner)
  :
  global_path_planner_(global_path_planner),
  follow_path_planner_(follow_path_planner)
{
}

ExceptionSubscriber::~ExceptionSubscriber()
{

}

void ExceptionSubscriber::init_subscriber()
{

}

void ExceptionSubscriber::topic_callback(const Exception::SharedPtr msg)
{

}

}  // namespace navigator