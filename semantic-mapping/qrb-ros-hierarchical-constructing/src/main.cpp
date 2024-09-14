
//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear
#include "hierarchical_constructing/hierarchical_constructing.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("hierarchical_constructing");

  RCLCPP_INFO(node->get_logger(), "GOGO");

  auto hierarchicalConstructor = std::make_shared<HierarchicalConstructingNode>(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
}