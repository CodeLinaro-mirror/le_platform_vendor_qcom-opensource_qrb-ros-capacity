// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _POSE_ESTIMATOR_HEADER_
#define _POSE_ESTIMATOR_HEADER_

#include <memory>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vector>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include "object_manipulation_service/rv_item.hpp"
#include "manipulator_interfaces/msg/detection.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "rvGraspPoseEstimation.h"

#include <condition_variable>


struct Bottle{
    geometry_msgs::msg::Pose pose;
    float x1;
    float y1;
    float x2;
    float y2;
    float confidence;
    std::string classification;
    rv_gpe::Shape shape;
};

class PoseEstimator
{
    public:
        PoseEstimator(const std::shared_ptr<rclcpp::Node>& node);
        ~PoseEstimator();
        std::map<int, Bottle> bottles;
        std::mutex bottles_mtx;
        void startPoseEstimation();
        void endPoseEstimation();
        void clearBottles();
        void setDbgMotion(bool dbg_flag);
        void setApproximateOrientation(tf2::Quaternion perpendicularOrientation);
    private:
        void poseEstimation(cv::Mat color_img, cv::Mat depth_img, std_msgs::msg::Header color_header, std_msgs::msg::Header depth_header, manipulator_interfaces::msg::Detection det_res);
        void receiveNewData(const sensor_msgs::msg::Image::SharedPtr color_img,
                  const sensor_msgs::msg::Image::SharedPtr depth_img,
                  const manipulator_interfaces::msg::Detection detection_res);
        void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
        void pose_estimation_proc();
        bool atEdgeOfImage(int x1, int y1, int x2, int y2);
        geometry_msgs::msg::Pose generateNewPose_xyz(geometry_msgs::msg::Pose goal, double x, double y, double z);
        
        void estimateOnePoint(cv::Mat color, cv::Mat depth, rv_gpe::BBox2D bbox2d, rvPose6DQT tfCameraToArm, geometry_msgs::msg::Pose & graspPose);
        rv_gpe::Shape convertTypeToShape(std::string classification);

        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
        std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> color_sub_;
        std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> depth_sub_;
        std::shared_ptr<message_filters::Subscriber<manipulator_interfaces::msg::Detection>> detection_sub_;

        typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image, manipulator_interfaces::msg::Detection> MySyncPolicy;
        std::shared_ptr<message_filters::Synchronizer<MySyncPolicy>> sync_;
        cv::Mat color_image;
        cv::Mat depth_image;
        std_msgs::msg::Header colorimg_header;
        std_msgs::msg::Header depthimg_header;
        manipulator_interfaces::msg::Detection det_res;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr res_pub;
        std::shared_ptr<rclcpp::Node> node_;
        tf2_ros::Buffer tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        std::string dbg_dir_path_;
        double camera_cx;
        double camera_cy;
        double camera_fx;
        double camera_fy;
        rv_prod::ProductTable products;
        std::shared_ptr<rv_gpe::GraspPoseEstimation> grasp_pose_estimator;
        const rmw_qos_profile_t my_qos =
        {
            RMW_QOS_POLICY_HISTORY_KEEP_LAST,
            3,
            RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,  // best_effort, reliable
            RMW_QOS_POLICY_DURABILITY_VOLATILE, // volatile, transient_local, 
            RMW_QOS_DEADLINE_DEFAULT,
            RMW_QOS_LIFESPAN_DEFAULT,
            RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
            RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
            false
        };
        bool camera_info_received_;
        bool dbg_motion;
        bool pose_estimation_flag_;  // whether to estimate object pose for grasping
        std::condition_variable data_cond;
		std::mutex mut;
		bool stop_proc;
		bool image_updated;
        rv_gpe::Quaternion approximateOrientation;
		std::shared_ptr<std::thread> pose_esti_thread;

        // debug param
        rvCameraIntrinsic intrinsic;
};

#endif
