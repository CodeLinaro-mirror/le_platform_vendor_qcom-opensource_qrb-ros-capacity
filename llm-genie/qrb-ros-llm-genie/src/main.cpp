//=============================================================================
//
//Copyright (c) 2025 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear
//
//=============================================================================

//ROS2 common headers

#include "llm_genie.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LlmGenieNode>("tinyllama"));
    rclcpp::shutdown();

}