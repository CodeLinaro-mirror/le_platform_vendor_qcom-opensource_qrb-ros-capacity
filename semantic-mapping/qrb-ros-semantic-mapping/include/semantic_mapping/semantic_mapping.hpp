//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <manipulator_interfaces/msg/detection.hpp>
#include <hierarchical_msgs/msg/object_list.hpp>

#include <iostream>
#include <fstream>
#include <stdlib.h>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <random>

#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

#include "json.hpp"
#include "rvSemanticMapping.h"
#include "rv.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace rv_sm;
class SemanticMappingNode
{
public:
    SemanticMappingNode(const std::shared_ptr<rclcpp::Node>& node);
    ~SemanticMappingNode();

private:
    void detectionCallback(const sensor_msgs::msg::Image::SharedPtr rgb_msg, const sensor_msgs::msg::Image::SharedPtr depth_msg,
                                            const manipulator_interfaces::msg::Detection detection_msg);
    void poseCounterCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose_counter_msg);
    void navGoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr goal_msg);
    bool transforInt8toFloat(std::vector<int8_t> int8Data, std::vector<float> & floatData, uint16_t length);
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> color_sub_;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> depth_sub_;
    std::shared_ptr<message_filters::Subscriber<manipulator_interfaces::msg::Detection>> detection_sub_;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image, manipulator_interfaces::msg::Detection> detectionSyncPolicy;
    std::shared_ptr<message_filters::Synchronizer<detectionSyncPolicy>> detection_sync_policy_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher;
    rclcpp::Publisher<hierarchical_msgs::msg::ObjectList>::SharedPtr object_list_publisher; 
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_counter_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_2D_nav_sub_;
    std::shared_ptr<rclcpp::Node> node_;
    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::string config_path;
    rvCameraIntrinsic intrinsic;
    std::shared_ptr<rv_sm::SemanticMapping> semantic_mapper;
    std::string saveMapPath;
    std::string world_frame, camera_frame;
    float show_flag;
    std::vector<std::vector<float>> objectColor;
    bool readConfigFile(std::string configPath);
    cv::Point2f counterPose;
    mappingConfigPara configPara;
    bool isWorking;
    size_t clickTimes;
    std::mutex workingMutex;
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
    size_t colorId;
    std::unordered_map<std::string, size_t> colorIdCorre;
};