/*
 * Copyright (c) 2023-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#ifndef LOCAL_POSE_ESTIMATOR_HPP_
#define LOCAL_POSE_ESTIMATOR_HPP_
#include<eigen3/Eigen/Core>
#include<iostream>
#include <pcl/point_types.h>
#include<pcl/common/common_headers.h>
#include<pcl/PCLHeader.h>
#include<pcl/registration/icp.h>
#include<pcl/io/pcd_io.h>
#include<pcl/registration/transformation_estimation_2D.h>
#include<pcl/registration/transformation_estimation_lm.h>
#include<pcl/registration/transformation_estimation.h>
#include<pcl/registration/icp_nl.h>

#include <memory>
#include <mutex>


class LocalPoseEstimator 
{
public:
    LocalPoseEstimator();

    ~LocalPoseEstimator();

    bool set_target_pcd(const std::string& pcd_file_name);
    void get_robot_local_pose(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                                                Eigen::Vector2f& pose_xy,
                                                double& yaw,float& score);
    
    void get_lidar_pose_once(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,Eigen::Vector2f& pose_xy,
                                                double& yaw,float& score,Eigen::Matrix2f& rotation,Eigen::Vector2f& translation);
private:

    void init_esitmator();
    pcl::PointCloud<pcl::PointXYZ> target_cloud;
    Eigen::Matrix2f rot_l2r;
    Eigen::Vector2d last_xy;
    bool is_first_time=true;
    double last_yaw;
    bool icp_estimate(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,Eigen::Matrix2f& rotation,Eigen::Vector2f& translation,float& fit_score,Eigen::Matrix4f& guess);
    bool icp_once(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,Eigen::Matrix2f& rotation,Eigen::Vector2f& translation,float& fit_score);
   






};
#endif