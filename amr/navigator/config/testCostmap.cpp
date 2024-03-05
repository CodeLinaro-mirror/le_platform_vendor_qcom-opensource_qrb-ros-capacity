/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"   
#include "CostMap2DROS.h"

int main(int argc, char ** argv)
{
  std::string confPath = "/data/nav/costmap.yaml";

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostMap2DROS>(confPath));
  rclcpp::shutdown();

  return 0;
}

gpp: costmap2dR
lpp: costmap2dR