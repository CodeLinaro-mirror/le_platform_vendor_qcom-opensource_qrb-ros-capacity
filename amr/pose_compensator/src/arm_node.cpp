/*
 * Copyright (c) 2023-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include"arm_node.hpp"

ArmNode::ArmNode(const std::shared_ptr<LocalPoseEstimator>& pose_estimator
 ,const std::shared_ptr<ArmControlClients>& arm_controller):
 Node("final_navi"),
 pose_estimator_(pose_estimator),
 arm_controller_(arm_controller)
{
    rclcpp::CallbackGroup::SharedPtr my_group;
    my_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt = rclcpp::SubscriptionOptions();
    sub_opt.callback_group = my_group;
    laser_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        1,
        std::bind(&ArmNode::laser_callback, this, std::placeholders::_1), sub_opt);
    pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    service_=create_service<arm_interfaces::srv::ArmCmd>("station_id",std::bind(&ArmNode::handle_arm_request,
    this, std::placeholders::_1, std::placeholders::_2));
    current_state_=wait_for_request;
    bool arm_connected=arm_controller->initialize();
    if(arm_connected){
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "start pose compensator service");
    }else{
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "failed to connect the arm robot!");
    }
}

void ArmNode::handle_arm_request(const std::shared_ptr<arm_interfaces::srv::ArmCmd::Request> request,
          std::shared_ptr<arm_interfaces::srv::ArmCmd::Response> response)
{
    std::unique_lock<std::mutex> lck(mtx_);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "recieve command type = %d",request->command_type);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "recieve station id = %d",request->station_id);
    station_id_=request->station_id;

    if(request->command_type == initialize_arm_pose){
        std::vector<float> theta_v={67.0/180*CV_PI,87.0/180*CV_PI,-29.0/180*CV_PI};
        cv::Mat R_temp=arm_controller_->zyx_euler2matrix(theta_v);
        cv::Mat T_temp=(cv::Mat_<float>(3,1) <<0.116,-0.095,0.8);
        arm_controller_->move_to(R_temp,T_temp);
        response->result=true;
        return ;
    }
    if(request->command_type == save_info){ // save data
        saved_laser_count_=0;
        point_cloud_.clear();
        current_state_=saving_point_cloud;
    }else if(request->command_type == check_all_station){ //check all ids
        std::vector<int> all_ids;
        all_ids=file_manager_.get_all_record_station();
        for(int i=0;i<all_ids.size();++i){
            response->ids.push_back(u_int8_t(all_ids[i]));
        }
        response->result=true;
        return ;
    }else if(request->command_type == check_one_station){ //check a specific station
        bool ret;
        ret=file_manager_.check_station_exsist(station_id_);
        response->result=ret;
        return ;
    }else if(request->command_type == delete_one_station){ //delete a specific station
        bool ret;
        ret=file_manager_.delete_station_info(station_id_);
        response->result=ret;
        return ;
    }

    else if(request->command_type == pose_compensate){

        current_state_=read_pre_info;

    }else{
        current_state_=wait_for_request;
        response->result=false;
        return ;
    }
    cv_.wait(lck);

    if(this->current_state_ == done){
        current_state_=wait_for_request;
        response->result=true;

    }else{
        current_state_=wait_for_request;
        response->result=false;

    }
}

ArmNode::~ArmNode()
{
}
bool ArmNode::read_file()
{
    std::string pcd_file_name="point_cloud"+std::to_string(station_id_)+".pcd";
    std::string arm_pose_file_name="arm_pose"+ std::to_string(station_id_)+".xml";
    bool opened = pose_estimator_->set_target_pcd(pcd_file_name);
    if(!opened){
        return false;
    }
    cv::FileStorage file(arm_pose_file_name,cv::FileStorage::READ);
    if(!file.isOpened()){
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Pose file read failure");
        return false;
    }
    file["rot"]>>R_e1b1_;
    file["t"]>>T_e1b1_;
    file.release();
    return true;
}
void ArmNode::publish_twist(double vx,double vy,double vz)
{
    geometry_msgs::msg::Twist twist;
    twist.linear.x = vx;
    twist.linear.y = vy;
    twist.angular.z = vz;
    pub_->publish(twist);
}

double ArmNode::two_vector_angel(const Eigen::Vector2f&a, const Eigen::Vector2f& b)
{
    double dot=a.dot(b);
    double theta=acos(dot/(a.norm()*b.norm()));
    double cross=a(0)*b(1)-a(1)*b(0);
    if(cross>0){

        //return theta;
    }else{
        theta=-theta;
    }
    if(theta>CV_PI/2){
        theta=theta-CV_PI;
        return theta;
    }
    if(theta<-CV_PI/2){
        theta=theta+CV_PI;
        return theta;
    }
    return theta;
}
bool ArmNode::has_obstacle(const pcl::PointCloud<pcl::PointXYZ>& src_cloud)
{
    for(std::size_t i=0;i<src_cloud.size();++i){
        double norm=sqrt(src_cloud[i].x*src_cloud[i].x+src_cloud[i].y*src_cloud[i].y);
        if(norm<0.05){
            return true;
        }
    }
    return false;
}

void ArmNode::laser_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
{
    //std::cout<<"laser_callback"<<std::endl;
    if(current_state_ == wait_for_request){
        return ;
    }
    if(current_state_ == read_pre_info){
        bool file_open = read_file();
        if(!file_open){
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Can't read file. Exit pose compensation");
            cv_.notify_one();
            return ;
        }
        current_state_ = adjust_angel;
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "File loaded. Start pose compensation");
        return ;
    }
    if(current_state_ == saving_point_cloud){
        laser_msg2point_cloud(scan_msg,point_cloud_);
        saved_laser_count_++;
        if(saved_laser_count_==10){
            current_state_=saving_arm_pose;
            std::string pcd_file_name="point_cloud"+std::to_string(station_id_)+".pcd";
            pcl::io::savePCDFile(pcd_file_name,point_cloud_,true);
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "saved point cloud size = %d",point_cloud_.size());
        }else{
            return ;
        }

    }
    if(current_state_==saving_arm_pose){

        std::string xml_file_name="arm_pose"+std::to_string(station_id_)+".xml";

        cv::FileStorage file(xml_file_name,cv::FileStorage::WRITE);
        cv::Mat rot;
        cv::Mat t;
        arm_controller_->get_pose(rot,t);
        file<<"rot"<<rot;
        file<<"t"<<t;
        file.release(); 
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), xml_file_name+" saved");
        current_state_=done;
        cv_.notify_one();
        return ;


    }    
    pcl::PointCloud<pcl::PointXYZ> src_cloud;
    float score;

    laser_msg2point_cloud(scan_msg,src_cloud);
    Eigen::Matrix2f rotation;
    Eigen::Vector2f translation;
    pose_estimator_->get_lidar_pose_once(src_cloud,pose_xy_,yaw_,score,rotation,translation);
    switch(current_state_){
        case adjust_angel:
            if(pose_xy_.norm()<0.05){
                current_state_=position_reached;
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Initial positon is satisfied with diff = %f, jump to adjust arm",pose_xy_.norm());
                return;
            }
            if((score>0.07 ||abs(yaw_/3.14*180)>8)){
                float direction=yaw_>0?-1.0:1.0;
                publish_twist(0, 0, direction*0.17);
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Adjust Angel with diff = %lf",abs(yaw_/3.14*180));
            }else{
                publish_twist(0,0,0);
                current_state_=angel_reached;
            }
            return ;
        case angel_reached:
            publish_twist(0,0,0);
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Angel Reached");
            sleep(3);
            current_state_=adjust_position;
            return ;
        case adjust_position:
            if(fabs(pose_xy_(0))>0.045 && !has_obstacle(src_cloud)){
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Adjust Position with x diff = %f",fabs(pose_xy_(0)));
                    if(pose_xy_(0)<0){
                        publish_twist(-0.1, 0, 0);
                    }else{
                        publish_twist(0.1, 0, 0);
                    }
                    return;
            }else{
                publish_twist(0,0,0);
                current_state_=position_reached;
            }
            return ;
        case position_reached:
            publish_twist(0,0,0);
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Position Reached");
            sleep(1);
            current_state_=adjust_arm;
            return ;
        case adjust_arm:
            {
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Adjusting Arm");
                cv::Mat R_e1b2;
                cv::Mat T_e1b2;
                calculate_arm_end_pose(R_e1b2,T_e1b2);
                bool success = arm_controller_->move_to(R_e1b2,T_e1b2);
                if(!success){
                    arm_controller_->move_to(R_e1b1_,T_e1b1_);
                }
            }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Compensation Finish");
            current_state_=done;
            return ;
        case done:
            cv_.notify_one();
            break;
    }

}
void ArmNode::laser_msg2point_cloud(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg,
    pcl::PointCloud<pcl::PointXYZ>& src_cloud)
{
    sensor_msgs::msg::PointCloud pointsFromScan;
    pointsFromScan.header = scan_msg->header;
    int scan_count = scan_msg->ranges.size();
    for (int i = 0; i < scan_count; ++i) {

        if (!std::isfinite(scan_msg->ranges[i]) || scan_msg->ranges[i]>1.6){
            continue;
        }
        double angle_each = scan_msg->angle_min + scan_msg->angle_increment * i;
        if (abs(angle_each) < 80/180*CV_PI ){
            continue;
        }        
        
        pcl::PointXYZ src_point;

        src_point.x = scan_msg->ranges[i] * cos(angle_each);
        src_point.y = scan_msg->ranges[i] * sin(angle_each);
        src_point.z = 0;
        if(sqrt(src_point.x*src_point.x + src_point.y*src_point.y)>=3.1){
            continue;
        }        
        src_cloud.push_back(src_point);
    }
}
void ArmNode::calculate_arm_end_pose(cv::Mat& R_e1b2, cv::Mat& T_e1b2)
{
    Eigen::Vector2f t_l2l1=pose_xy_;
    cv::Mat T_l2l1=(cv::Mat_<float>(3,1)<<t_l2l1(0),t_l2l1(1),0);
    double yaw_l2l1=yaw_;
    cv::Mat R_l2l1 = (cv::Mat_<float>(3,3) <<
                            cos(yaw_l2l1),       -sin(yaw_l2l1), 0, 
                            sin(yaw_l2l1),       cos(yaw_l2l1),0,
                            0            ,            0      , 1.0); //l2  To l1
    
    cv::Mat R_l2b=(cv::Mat_<float>(3,3) <<
                        cos(theta_),       -sin(theta_),  0,
                         sin(theta_),       cos(theta_),  0,
                         0,        0,  1);  //arm_base To LiDAR
    cv::Mat T_l2b=(cv::Mat_<float>(3,1) <<
                       0, -0.25 ,  -0.15);  //arm_base To LiDAR
    cv::Mat R_b2l=R_l2b.t();
    cv::Mat T_b2l=-1.0*R_b2l*T_l2b;
    cv::Mat R_l1l2=R_l2l1.t();
    cv::Mat T_l1l2=-1.0*R_l1l2*T_l2l1;
    R_e1b2=R_l2b*R_l1l2*R_b2l*R_e1b1_;
    T_e1b2=R_l2b*R_l1l2*R_b2l*T_e1b1_ + R_l2b*R_l1l2*T_b2l + R_l2b*T_l1l2+T_l2b;  

}