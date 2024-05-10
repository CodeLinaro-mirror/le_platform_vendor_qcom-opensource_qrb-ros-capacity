/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include"arm_controller.hpp"

ArmController::ArmController(/* args */)
{
}

ArmController::~ArmController()
{
}

bool ArmController::initialize()
{
    robot_info_ = dis_.resolve();
    if(robot_info_.empty()){
        return false;
    }
    robot_=new lebai::l_master::Robot(robot_info_[0].ip_address);
    robot_->start_sys();

    std::cout<<"connected to robot "<<std::endl;

    return true;

}

void ArmController::move_to(const cv::Mat& rot,const cv::Mat& t)
{
    lebai::l_master::CartesianPose target_pose;
    matrix2lebaiPose(rot,t,target_pose);
    bool is_reachble=false;
    while(!is_reachble){
        try
        {
            robot_->movej(target_pose,1.0, 0.5, 0.0, 0.0);
            is_reachble=true;
        }
        catch(const std::exception& e)
        {
            float arm_x = target_pose["x"];
            float arm_y = target_pose["y"];
            if( fabs(arm_x)>=fabs(arm_y) ){
                if(arm_x>0){
                    arm_x-=0.01;
                }else{
                    arm_x+=0.01;
                }
            }else{
                if(arm_y>0){
                    arm_y-=0.01;
                }else{
                    arm_y+=0.01;
                }
            }
            target_pose["x"]=arm_x;
            target_pose["y"]=arm_y;
        }

    }

    robot_->wait_move();
    std::cout<<"arm achived"<<std::endl;
}
cv::Mat ArmController::zyx_euler2matrix(const std::vector<float>& theta)
{
    cv::Mat R_x = (cv::Mat_<float>(3,3) <<
                1,       0,              0,
                0,       cos(theta[0]),   -sin(theta[0]),
                0,       sin(theta[0]),   cos(theta[0])
                );
        // Calculate the Y component of the rotation matrix
    cv::Mat R_y = (cv::Mat_<float>(3,3) <<
                    cos(theta[1]),    0,      sin(theta[1]),
                    0,               1,      0,
                    -sin(theta[1]),   0,      cos(theta[1]));

        // Calculate the Z component of the rotation matrix
    cv::Mat R_z = (cv::Mat_<float>(3,3) <<
                    cos(theta[2]),    -sin(theta[2]),      0,
                    sin(theta[2]),    cos(theta[2]),       0,
                    0,               0,                  1);
        // merge
    cv::Mat R = R_z * R_y * R_x;
    return R;
}

void ArmController::get_pose(cv::Mat& rot,cv::Mat& t)
{
    lebai::l_master::CartesianPose end_pose;
    end_pose=robot_->get_actual_tcp_pose();
    std::vector<float> euler;
    euler.push_back(end_pose["rx"]);

    euler.push_back(end_pose["ry"]);
    euler.push_back(end_pose["rz"]);
    std::cout<<"rz: "<<end_pose["rz"]<<" ry: "<<end_pose["ry"]<<" rx: "<<end_pose["rx"]<<std::endl;
    rot=zyx_euler2matrix(euler);
    t=(cv::Mat_<float>(3,1)<<end_pose["x"],end_pose["y"],end_pose["z"]);
}

void ArmController::make_increment(const cv::Mat& rot,const cv::Mat& t)
{
    lebai::l_master::CartesianPose target_pose;
    Eigen::Matrix3d rotation;
    cv::Mat temp=rot;
    temp.convertTo(temp,CV_64F);
    cv::cv2eigen(temp,rotation);
    Eigen::Vector3d eulerAngle=rotation.eulerAngles(2,1,0); //ZYX eulerAngle
    target_pose.insert(std::make_pair("rz",eulerAngle(0)+0.02));
    target_pose.insert(std::make_pair("ry",eulerAngle(1)));
    target_pose.insert(std::make_pair("rx",eulerAngle(2)));
    target_pose.insert(std::make_pair("x",t.at<float>(0,0)+0.05));
    target_pose.insert(std::make_pair("y",t.at<float>(1,0)+0.043));
    target_pose.insert(std::make_pair("z",t.at<float>(2,0)+0.005));
    robot_->movej(target_pose,1.0, 0.5, 0.0, 0.0);
    robot_->wait_move();

}

void ArmController::make_translation(const cv::Mat& rot,const cv::Mat& t,const std::vector<int>& directions,const std::vector<float>& scalars)
{
    lebai::l_master::CartesianPose target_pose;
    Eigen::Matrix3d rotation;
    cv::Mat temp=rot;
    temp.convertTo(temp,CV_64F);
    cv::cv2eigen(temp,rotation);
    matrix2lebaiPose(rot,t,target_pose);
    target_pose["x"]+=directions[0]*scalars[0];
    target_pose["y"]+=directions[1]*scalars[1];
    target_pose["z"]+=directions[2]*scalars[2];

    robot_->movej(target_pose,1.0, 0.5, 0.0, 0.0);
    robot_->wait_move();

}

bool ArmController::is_pose_reachable(const cv::Mat& rot,const cv::Mat& t)
{
    lebai::l_master::CartesianPose target_pose;
    matrix2lebaiPose(rot,t,target_pose);
    lebai::l_master::KinematicsInverseResp inverse_info;
    lebai::l_master::DoubleVector current_joint_angle;
    current_joint_angle=robot_->get_actual_joint_positions();
    inverse_info=robot_->kinematics_inverse(target_pose,current_joint_angle);
    return inverse_info.ok;
}
void ArmController::matrix2lebaiPose(const cv::Mat& rot,const cv::Mat& t,lebai::l_master::CartesianPose& target_pose)
{
    Eigen::Matrix3d rotation;
    cv::Mat temp=rot;
    temp.convertTo(temp,CV_64F);
    cv::cv2eigen(temp,rotation);
    Eigen::Vector3d eulerAngle;
    double epsilon=1e-12;
    double pitch=atan2(-rotation(2,0),sqrt(cv::detail::sqr(rotation(0,0))+cv::detail::sqr(rotation(1,0))));
    double yaw,roll;

    if(fabs(pitch)>(M_PI_2-epsilon)){
      yaw=atan2(-rotation(0,1),rotation(1,1));
      roll=0.0;
    }else{
      roll=atan2(rotation(2,1),rotation(2,2));
      yaw=atan2(rotation(1,0),rotation(0,0));

    }
    eulerAngle(0)=yaw;
    eulerAngle(1)=pitch;
    eulerAngle(2)=roll;
    std::cout<<"euler: "<<eulerAngle<<std::endl;
    target_pose.insert(std::make_pair("rz",eulerAngle(0)));
    target_pose.insert(std::make_pair("ry",eulerAngle(1)));
    target_pose.insert(std::make_pair("rx",eulerAngle(2)));
    target_pose.insert(std::make_pair("x",t.at<float>(0,0)));
    target_pose.insert(std::make_pair("y",t.at<float>(1,0)));
    target_pose.insert(std::make_pair("z",t.at<float>(2,0)));
}

/* std::vector<Eigen::Vector2d> */
