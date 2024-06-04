/*
 * Copyright (c) 2023-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#ifndef ARM_NODE_HPP_
#define ARM_NODE_HPP_
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_2d_msgs/msg/twist2_d_stamped.hpp"
#include "nav_2d_msgs/msg/twist2_d.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "local_pose_estimator.hpp"
#include "arm_interfaces/srv/arm_cmd.hpp"
#include "arm_control_clients.hpp"
#include "file_manager.hpp"
using std::placeholders::_1;

class ArmNode: public rclcpp::Node
{
private:
    /* data */
    int current_state_;
    int station_id_;
    std::mutex mtx_;
    cv::Mat R_e1b1_; //e1 To b1
    cv::Mat T_e1b1_;
    Eigen::Vector2f pose_xy_;
    double yaw_;
    int saved_laser_count_=0;
    double theta_=CV_PI/2;
    pcl::PointCloud<pcl::PointXYZ> point_cloud_; //for saving



    std::condition_variable cv_;
    std::shared_ptr<LocalPoseEstimator> pose_estimator_;
    //std::shared_ptr<ArmController> arm_controller_;
    std::shared_ptr<ArmControlClients> arm_controller_;
    FileManager file_manager_;
    //rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscribe_;
    

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::Service<arm_interfaces::srv::ArmCmd>::SharedPtr service_;
    void laser_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg);
    void laser_msg2point_cloud(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg,
    pcl::PointCloud<pcl::PointXYZ>& src_cloud);
    bool has_obstacle(const pcl::PointCloud<pcl::PointXYZ>& src_cloud);
    double two_vector_angel(const Eigen::Vector2f&a, const Eigen::Vector2f& b);
    void handle_arm_request(const std::shared_ptr<arm_interfaces::srv::ArmCmd::Request> request,
          std::shared_ptr<arm_interfaces::srv::ArmCmd::Response> response);
    bool read_file();
    void publish_twist(double vx,double vy,double vz);
    void calculate_arm_end_pose(cv::Mat& R_e1b2, cv::Mat& T_e1b2);
    enum arm_task_state{
        wait_for_request = 0,
        read_pre_info=1,
        adjust_angel=2,
        angel_reached=3,
        adjust_position=4,
        position_reached=5,
        adjust_arm=6,
        saving_point_cloud=7,
        saving_arm_pose=8,
        done=9
    };
    enum command_type{
        save_info = 0,
        pose_compensate = 1,
        check_all_station = 2,
        check_one_station = 3,
        delete_one_station = 4,
        initialize_arm_pose = 5
    };
public:
    ArmNode(const std::shared_ptr<LocalPoseEstimator>& pose_estimator,
        const std::shared_ptr<ArmControlClients>& arm_controller);
    ~ArmNode();
};
#endif
