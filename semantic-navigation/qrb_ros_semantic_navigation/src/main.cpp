/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "rclcpp/rclcpp.hpp"

#include "semantic_navigation/semantic_navigation.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SemanticNavigationNode>("semantic_navigation_service"));
  rclcpp::shutdown();
}

