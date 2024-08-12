/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#ifndef ARM_CONTROL_SERVICES_HPP_
#define ARM_CONTROL_SERVICES_HPP_
#include<opencv2/opencv.hpp>
#include<iostream>
#include<map>
#include<memory>
#include<string>
#include<vector>
#include<array>
#include<eigen3/Eigen/Core>
#include<eigen3/Eigen/Dense>
#include<opencv2/core/eigen.hpp>
#include "rclcpp/rclcpp.hpp"
#include"qti_arm_interfaces/srv/arm_move_tcp_pose.hpp"
#include"qti_arm_interfaces/srv/arm_get_mode.hpp"
#include"qti_arm_interfaces/srv/arm_target_reachable.hpp"
#include"qti_arm_interfaces/srv/arm_get_tcp_pose.hpp"
#include"qti_arm_interfaces/srv/arm_set_mode.hpp"
using namespace std::chrono_literals;


class ArmControlClients : public rclcpp::Node
{

private:
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr this_node_;
    rclcpp::Client<qti_arm_interfaces::srv::ArmMoveTcpPose>::SharedPtr arm_movej_client_;
    rclcpp::Client<qti_arm_interfaces::srv::ArmGetMode>::SharedPtr arm_state_client_;
    rclcpp::Client<qti_arm_interfaces::srv::ArmTargetReachable>::SharedPtr arm_target_reachable_client_;
    rclcpp::Client<qti_arm_interfaces::srv::ArmGetTcpPose>::SharedPtr arm_tcp_pose_client_;
    rclcpp::Client<qti_arm_interfaces::srv::ArmSetMode>::SharedPtr arm_teach_mode_client_;
    bool call_move_service(const std::map<std::string,double>& pose);
    bool call_state_service();
    bool call_arm_target_reachable_service(const std::map<std::string,double>& pose);
    bool call_tcp_pose_service(std::map<std::string,double>& pose);
    bool call_teach_mode_service(bool enable);
    void matrix2armPose(const cv::Mat& rot,const cv::Mat& t,std::map<std::string,double>& target_pose);

public:
    bool move_to(const cv::Mat& rot,const cv::Mat& t);
    bool get_pose(cv::Mat& rot,cv::Mat& t);
    cv::Mat zyx_euler2matrix(const std::vector<float>& theta);
    bool is_pose_reachable(const cv::Mat& rot,const cv::Mat& t);
    void print_pose(const cv::Mat& rot,const cv::Mat& t, std::string pre_string);
    bool initialize();
    ArmControlClients();
    ~ArmControlClients();
};
#endif