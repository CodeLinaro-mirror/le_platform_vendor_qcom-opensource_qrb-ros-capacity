/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include"local_pose_estimator.hpp"

LocalPoseEstimator::LocalPoseEstimator(){
    init_esitmator();
    std::cout<<"Start LocalPoseEstimator"<<std::endl;
}
LocalPoseEstimator::~LocalPoseEstimator()
{

}

void LocalPoseEstimator::init_esitmator()
{
    last_yaw=0;
    last_xy(0)=0;
    last_xy(1)=0;
    is_first_time=true;

    rot_l2r<<-1.0,0,0,-1.0;
}

bool LocalPoseEstimator::set_target_pcd(const std::string& pcd_file_name)
{
    if(!target_cloud.empty()){
        target_cloud.clear();
    }
    if (pcl::io::loadPCDFile<pcl::PointXYZ> (pcd_file_name, target_cloud) == -1)
    {
        PCL_ERROR ("Couldn't read file test_pcd.pcd \n");
        return false;
    }else{
        std::cout<<"loaded point cloud"<<std::endl;
        return true;

    }
    last_yaw=0;
    last_xy(0)=0;
    last_xy(1)=0; 
    is_first_time=true;
}

bool LocalPoseEstimator::icp_estimate(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                                    Eigen::Matrix2f& rotation,Eigen::Vector2f& translation,
                                    float& fit_score,Eigen::Matrix4f& guess)
{
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>::Ptr est(new pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>);
    icp.setTransformationEstimation(est);
    icp.setMaxCorrespondenceDistance(30);
    icp.setMaximumIterations(500);
    icp.setTransformationEpsilon(1e-6);
    icp.setEuclideanFitnessEpsilon(1e-6);
    icp.setRANSACIterations(0);
    icp.setInputSource(source_cloud.makeShared());
    icp.setInputTarget(target_cloud.makeShared());
    pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
    if(is_first_time){
        icp.align(aligned_cloud);
        is_first_time=false;
    }else{
        icp.align(aligned_cloud,guess);
    }

    Eigen::Matrix4f transformation=icp.getFinalTransformation();
    rotation=transformation.block(0,0,2,2);
    translation=transformation.block(0,3,2,1);
    fit_score=icp.getFitnessScore();
    return icp.hasConverged();
}

void LocalPoseEstimator::get_robot_local_pose(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                                                Eigen::Vector2f& pose_xy,
                                                double& yaw,
                                                float& score)
{
    Eigen::Matrix2f rotation;
    Eigen::Vector2f translation;
    float fit_score;
    Eigen::Matrix4f guess;

    guess<<cos(last_yaw),-sin(last_yaw),0,last_xy(0),
            sin(last_yaw),cos(last_yaw),0,last_xy(1),
            0            , 0           ,1, 0,
            0            , 0           ,0, 1;
    icp_estimate(source_cloud,rotation,translation,fit_score,guess);
    score=fit_score;
    std::cout<<"fit_score= "<<fit_score<<std::endl;
    float sine=-rotation(0,1);
    float cosine=rotation(0,0);
    yaw=atan2(sine,cosine);
    pose_xy=rot_l2r*translation;
    last_xy(0)=translation(0);
    last_xy(1)=translation(1);
    last_yaw=yaw;


}
void LocalPoseEstimator::get_lidar_pose_once(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,Eigen::Vector2f& pose_xy,
                                                double& yaw,float& score,Eigen::Matrix2f& rotation,Eigen::Vector2f& translation)
{

    float fit_score;

    icp_once(source_cloud,rotation,translation,fit_score);
    score=fit_score;
    std::cout<<"fit_score= "<<fit_score<<std::endl;
    float sine=-rotation(0,1);
    float cosine=rotation(0,0);
    yaw=atan2(sine,cosine);
    pose_xy=translation;
    last_xy(0)=translation(0);
    last_xy(1)=translation(1);
    last_yaw=yaw;
}
bool LocalPoseEstimator::icp_once(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,Eigen::Matrix2f& rotation,Eigen::Vector2f& translation,float& fit_score)
{
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>::Ptr est(new pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>);
    icp.setTransformationEstimation(est);
    icp.setMaxCorrespondenceDistance(30);
    icp.setMaximumIterations(500);
    icp.setTransformationEpsilon(1e-6);
    icp.setEuclideanFitnessEpsilon(1e-6);
    icp.setRANSACIterations(0);
    icp.setInputSource(source_cloud.makeShared());
    icp.setInputTarget(target_cloud.makeShared());
    pcl::PointCloud<pcl::PointXYZ> aligned_cloud;

    icp.align(aligned_cloud);

    Eigen::Matrix4f transformation=icp.getFinalTransformation();
    std::cout<<"transformation= \n"<<transformation<<std::endl;
    rotation=transformation.block(0,0,2,2);
    translation=transformation.block(0,3,2,1);
    fit_score=icp.getFitnessScore();
    return icp.hasConverged();
}