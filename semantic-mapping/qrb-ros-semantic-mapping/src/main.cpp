//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear

#include "semantic_mapping/semantic_mapping.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("semantic_mapping");

  RCLCPP_INFO(node->get_logger(), "GOGO");

  auto semanticMapper = std::make_shared<SemanticMappingNode>(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
}

