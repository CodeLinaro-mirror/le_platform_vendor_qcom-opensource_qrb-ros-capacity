/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/narrow_path_planner.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include "common/common.hpp"
#include "navigator_interfaces/srv/reduced_twist.hpp"
#include "path_planner/reduced_twist_service_client.hpp"


using namespace navigator;

class Demo
{
public:
  explicit Demo(NarrowPathPlanner& narrow_path)
  {
  }

private:

  NarrowPathPlanner* narrow_path_;
};

int main(int argc, char* argv[])
{

  return 0;
}
