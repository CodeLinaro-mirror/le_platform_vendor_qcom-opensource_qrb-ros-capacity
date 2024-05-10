/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "arm_node.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto arm_controller= std::make_shared<ArmController>();
    auto pose_estimator= std::make_shared<LocalPoseEstimator>();
    rclcpp::executors::MultiThreadedExecutor executor_;
    auto arm_node = std::make_shared<ArmNode>(pose_estimator,arm_controller);
    executor_.add_node(arm_node);
    executor_.spin();
    rclcpp::shutdown();
    return 0;
}
