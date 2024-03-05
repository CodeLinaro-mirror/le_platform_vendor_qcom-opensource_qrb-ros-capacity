/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef ARM_CONTROLLER_HPP_
#define ARM_CONTROLLER_HPP_

#include<lebai/robot.hh>
#include<lebai/config.hh>
#include<lebai/discovery.hh>
#include<lebai/lebai.hh>
#include<opencv2/opencv.hpp>
#include<iostream>
#include<eigen3/Eigen/Core>
#include<eigen3/Eigen/Dense>
#include<opencv2/core/eigen.hpp>
class ArmController
{
private:
    /* data */
    lebai::zeroconf::Discovery dis_;
    std::vector<lebai::zeroconf::ControllerInfo> robot_info_;
    lebai::l_master::Robot* robot_=nullptr;

    void matrix2lebaiPose(
      const cv::Mat& rot, const cv::Mat& t, lebai::l_master::CartesianPose& target_pose);
public:
    ArmController(/* args */);
    ~ArmController();
    bool initialize();

    void move_to(const cv::Mat& rot,const cv::Mat& t);
    void get_pose(cv::Mat& rot,cv::Mat& t);
    cv::Mat zyx_euler2matrix(const std::vector<float>& theta);
    void make_increment(const cv::Mat& rot,const cv::Mat& t);
    void make_translation(
      const cv::Mat& rot,
      const cv::Mat& t,
      const std::vector<int>& directions,
      const std::vector<float>& scalars);
    bool is_pose_reachable(const cv::Mat& rot,const cv::Mat& t);
};

#endif
