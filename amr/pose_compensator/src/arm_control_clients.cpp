/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include"arm_control_clients.hpp"
ArmControlClients::ArmControlClients():Node("ArmControlService")
{
    arm_movej_client_ = this->create_client<qti_arm_interfaces::srv::ArmMoveTcpPose>("arm_move_tcp_pose");
    arm_state_client_ = this->create_client<qti_arm_interfaces::srv::ArmGetMode>("arm_get_mode");
    arm_target_reachable_client_ = this->create_client<qti_arm_interfaces::srv::ArmTargetReachable>("arm_target_reachable");
    arm_tcp_pose_client_ = this->create_client<qti_arm_interfaces::srv::ArmGetTcpPose>("arm_get_tcp_pose");
    arm_teach_mode_client_ = this->create_client<qti_arm_interfaces::srv::ArmSetMode>("arm_set_mode");
    this_node_ = this->get_node_base_interface();
}
ArmControlClients::~ArmControlClients()
{

}


cv::Mat ArmControlClients::zyx_euler2matrix(const std::vector<float>& theta)
{
    cv::Mat R_x = (cv::Mat_<float>(3,3) <<
                1,       0,              0,
                0,       cos(theta[0]),   -sin(theta[0]),
                0,       sin(theta[0]),   cos(theta[0])
                );
    cv::Mat R_y = (cv::Mat_<float>(3,3) <<
                    cos(theta[1]),    0,      sin(theta[1]),
                    0,               1,      0,
                    -sin(theta[1]),   0,      cos(theta[1]));
    cv::Mat R_z = (cv::Mat_<float>(3,3) <<
                    cos(theta[2]),    -sin(theta[2]),      0,
                    sin(theta[2]),    cos(theta[2]),       0,
                    0,               0,                  1);
    cv::Mat R = R_z * R_y * R_x;
    return R;
}


void ArmControlClients::matrix2armPose(const cv::Mat& rot,const cv::Mat& t,std::map<std::string,double>& target_pose)
{
    Eigen::Matrix3d rotation;
    cv::Mat temp=rot;
    temp.convertTo(temp,CV_64F);
    cv::cv2eigen(temp,rotation);
    Eigen::Vector3d eulerAngle;
    double epsilon=1e-6;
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
    //std::cout<<"euler: "<<eulerAngle<<std::endl;
    target_pose.insert(std::make_pair("rz",eulerAngle(0)));
    target_pose.insert(std::make_pair("ry",eulerAngle(1)));
    target_pose.insert(std::make_pair("rx",eulerAngle(2)));
    target_pose.insert(std::make_pair("x",t.at<float>(0,0)));
    target_pose.insert(std::make_pair("y",t.at<float>(1,0)));
    target_pose.insert(std::make_pair("z",t.at<float>(2,0))); 
}




bool ArmControlClients::call_move_service(const std::map<std::string,double>& pose)
{
    //arm_movej_client_->async_send_request(request);
    while (!arm_movej_client_->wait_for_service(15s)){
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service.");
            return 0;
        }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
    }
    auto req_ptr = std::make_shared<qti_arm_interfaces::srv::ArmMoveTcpPose::Request>();
    req_ptr->rx = pose.at("rx");
    req_ptr->ry = pose.at("ry");
    req_ptr->rz = pose.at("rz");
    req_ptr->x = pose.at("x");
    req_ptr->y = pose.at("y");
    req_ptr->z = pose.at("z");
    if(arm_movej_client_->service_is_ready()){
        auto response = arm_movej_client_->async_send_request(req_ptr);
        if (rclcpp::spin_until_future_complete(this_node_, response) == rclcpp::FutureReturnCode::SUCCESS){
            if(response.get()->result){
                return true;
            }else{
                return false;
            }
        }
    }else{
        return false;
    }
}


bool ArmControlClients::call_state_service()
{
    while (!arm_state_client_->wait_for_service(30s)){
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service.");
            return 0;
        }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
    }
    auto req_ptr = std::make_shared<qti_arm_interfaces::srv::ArmGetMode::Request>();
    if(arm_state_client_->service_is_ready()){
        auto response = arm_state_client_->async_send_request(req_ptr);
        if (rclcpp::spin_until_future_complete(this_node_,response) == rclcpp::FutureReturnCode::SUCCESS){
            if(response.get()->result != 0){
                return true;
            }else{
                return false;
            }
        }
    }else{
        return false;
    }
}


bool ArmControlClients::call_arm_target_reachable_service(const std::map<std::string,double>& pose)
{
    while (!arm_target_reachable_client_->wait_for_service(15s)){
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service.");
            return 0;
        }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
    }
    auto req_ptr = std::make_shared<qti_arm_interfaces::srv::ArmTargetReachable::Request>();
    req_ptr->rx = pose.at("rx");
    req_ptr->ry = pose.at("ry");
    req_ptr->rz = pose.at("rz");
    req_ptr->x = pose.at("x");
    req_ptr->y = pose.at("y");
    req_ptr->z = pose.at("z");
    if(arm_target_reachable_client_->service_is_ready()){
        auto response = arm_target_reachable_client_->async_send_request(req_ptr);
        if (rclcpp::spin_until_future_complete(this_node_, response) == rclcpp::FutureReturnCode::SUCCESS){
            if(response.get()->result){
                return true;
            }else{
                return false;
            }
        }
    }else{
        return false;
    }
}


bool ArmControlClients::call_tcp_pose_service(std::map<std::string,double>& pose)
{
    while (!arm_tcp_pose_client_->wait_for_service(15s)){
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service.");
            return 0;
        }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
    }
    auto req_ptr = std::make_shared<qti_arm_interfaces::srv::ArmGetTcpPose::Request>();
    if(arm_tcp_pose_client_->service_is_ready()){
        auto response = arm_tcp_pose_client_->async_send_request(req_ptr);
        if (rclcpp::spin_until_future_complete(this_node_, response) == rclcpp::FutureReturnCode::SUCCESS){
            pose.insert(std::make_pair("rx",response.get()->rx));
            pose.insert(std::make_pair("ry",response.get()->ry));
            pose.insert(std::make_pair("rz",response.get()->rz));
            pose.insert(std::make_pair("x",response.get()->x));
            pose.insert(std::make_pair("y",response.get()->y));
            pose.insert(std::make_pair("z",response.get()->z));
            return true;
        }else{
            return false;
        }
    }else{
        return false;
    }

}


bool ArmControlClients::call_teach_mode_service(bool enable)
{
    while (!arm_teach_mode_client_->wait_for_service(15s)){
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service.");
            return 0;
        }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
    }
    auto req_ptr = std::make_shared<qti_arm_interfaces::srv::ArmSetMode::Request>();
    if(enable){
        req_ptr->control_mode = 2;
    }else{
        req_ptr->control_mode = 1;
    }
    if(arm_teach_mode_client_->service_is_ready()){
        auto response = arm_teach_mode_client_->async_send_request(req_ptr);
        if (rclcpp::spin_until_future_complete(this_node_, response) == rclcpp::FutureReturnCode::SUCCESS){

            return true;
        }else{
            return false;
        }
    }else{
        return false;
    }
}


/* public : */

bool ArmControlClients::move_to(const cv::Mat& rot,const cv::Mat& t)
{
    std::map<std::string,double> target_pose;
    matrix2armPose(rot,t,target_pose);
    int try_count = 0;
    while(!call_arm_target_reachable_service(target_pose) && try_count<3){
        try_count++;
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
    if(call_arm_target_reachable_service(target_pose)){
        call_move_service(target_pose);
        return true;
    }else{
        return false;
    }

}

bool ArmControlClients::get_pose(cv::Mat& rot,cv::Mat& t)
{
    std::map<std::string,double> end_pose;
    if(!call_tcp_pose_service(end_pose)){
        return false;
    }
    std::vector<float> euler;
    euler.push_back(end_pose["rx"]);

    euler.push_back(end_pose["ry"]);
    euler.push_back(end_pose["rz"]);
    //std::cout<<"rz: "<<end_pose["rz"]/3.14*180<<" ry: "<<end_pose["ry"]/3.14*180<<" rx: "<<end_pose["rx"]/3.14*180<<std::endl;
    rot=zyx_euler2matrix(euler);
    t=(cv::Mat_<float>(3,1)<<end_pose["x"],end_pose["y"],end_pose["z"]);
    return true;
}

bool ArmControlClients::is_pose_reachable(const cv::Mat& rot,const cv::Mat& t)
{
    std::map<std::string,double> pose;
    matrix2armPose(rot,t,pose);
    return call_arm_target_reachable_service(pose);
}
void ArmControlClients::print_pose(const cv::Mat& rot,const cv::Mat& t, std::string pre_string)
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
    std::cout<<pre_string<<"'s euler: \n"<<eulerAngle*180/3.14159<<std::endl;
    std::cout<<pre_string<<"'s xyz: \n"<<t<<std::endl;
}

bool ArmControlClients::initialize()
{
    return call_state_service();
}


