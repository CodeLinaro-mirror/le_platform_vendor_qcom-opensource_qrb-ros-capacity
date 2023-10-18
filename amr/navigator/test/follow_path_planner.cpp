/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/follow_path_planner.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include "common/common.hpp"
#include "navigator_interfaces/srv/reduced_twist.hpp"
#include "path_planner/narrow_path_planner.hpp"
#include "path_planner/reduced_twist_service_client.hpp"

#include "navigation_algorithm/nav_planner.hpp"

using namespace navigator;

class Demo
{
public:
  explicit Demo(std::shared_ptr<FollowPathPlanner>& follow_path_planner)
  {

  }


private:

  std::shared_ptr<FollowPathPlanner> follow_path_planner_;
};

class Demo2
{
public:
  explicit Demo2()
  {
  }

private:
};

int main(int argc, char** argv)
{
  return 0;
}