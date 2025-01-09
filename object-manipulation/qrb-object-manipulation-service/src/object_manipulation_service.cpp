<<<<<<< PATCH SET (a6f112 robotic-service: Fix moveit version problem for object manip)
<<<<<<< HEAD   (2c42ff Merge 7d9cf0c17ff898e9a95366b7162d1070bfea1a1a on remote bra)
=======
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/ros2_action_policy.hpp"
#include "object_manipulation_service/ros2_action_wrapper.hpp"
#include "object_manipulation_service/robot_arm_policy.hpp"
#include "manipulator_interfaces/action/manipulator.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // auto node = std::make_shared<RetailManipulator>();
    auto node = std::make_shared<rclcpp::Node>("object_manipulation_service");

    // node->declare_parameter<double>("x1", 0.0);
    // double x1 = node->get_parameter("x1").as_double();
    // Instantiate RetailManipulator and PoseEstimator
    auto retailManipulator = std::make_shared<rm::RetailManipulator>(node);  // Example instantiation
    
    // algorithms->connect_gripper();
    // algorithms->softgripper_close();
    // node->set_parameter(rclcpp::Parameter("node_name", "object_manipulation_service"));
    auto actionServer = std::make_shared<rv_action_wrapper::Ros2ActionWrapper<manipulator_interfaces::action::Manipulator, rm::RetailManipulator>>(
      node, "manipulator", retailManipulator.get(), node->get_node_options());
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
>>>>>>> CHANGE (faa6a2 robotic-service: Fix moveit version problem for object manip)
=======
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/ros2_action_policy.hpp"
#include "object_manipulation_service/ros2_action_wrapper.hpp"
#include "object_manipulation_service/robot_arm_policy.hpp"
#include "manipulator_interfaces/action/manipulator.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建一个带有自定义名称的节点
    // auto node = std::make_shared<RetailManipulator>();
    auto node = std::make_shared<rclcpp::Node>("object_manipulation_service");

    // node->declare_parameter<double>("x1", 0.0);
    // double x1 = node->get_parameter("x1").as_double();
    // Instantiate RetailManipulator and PoseEstimator
    auto retailManipulator = std::make_shared<rm::RetailManipulator>(node);  // Example instantiation
    
    // algorithms->connect_gripper();
    // algorithms->softgripper_close();
    // node->set_parameter(rclcpp::Parameter("node_name", "object_manipulation_service"));
    auto actionServer = std::make_shared<rv_action_wrapper::Ros2ActionWrapper<manipulator_interfaces::action::Manipulator, rm::RetailManipulator>>(
      node, "manipulator", retailManipulator.get(), node->get_node_options());
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
>>>>>>> BASE      (3e2d76 robotic-service: Introduce object manipulation service)
