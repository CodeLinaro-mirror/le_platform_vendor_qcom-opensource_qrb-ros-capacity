/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "control_center.h"
#include <memory>

using namespace std;

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  amr_controller::ControlCenter control;
  (control.executor_)->spin();
  rclcpp::shutdown();
  return 0;
}