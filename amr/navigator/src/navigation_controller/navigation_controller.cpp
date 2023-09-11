/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <utility>
#include "path_planner/path_publisher.hpp"

#include "navigation_controller/navigation_controller.hpp"

namespace navigator
{

NavigationController::NavigationController()
:
  local_conf_path_(declare_parameter<std::string>("local_costmap_conf", "/home/penwang/Code/ros/navigator/navigator/config/local_costmap.yaml")),
  global_conf_path_(declare_parameter<std::string>("global_costmap_conf", "/home/penwang/Code/ros/navigator/navigator/config/global_costmap.yaml"))
{
}

NavigationController::~NavigationController()
{
}

void NavigationController::init_nodes()
{
}
}
