/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NARROW_LOCAL_DEMO_LASER_FEATURE_ROS_H
#define NARROW_LOCAL_DEMO_LASER_FEATURE_ROS_H

#include <vector>
#include <iostream>
#include <stdio.h>
#include <math.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <rcutils/error_handling.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>

#include "extract_line_feature.h"
#include "twist_publisher.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "narrow_drawer.hpp"
#include "common/common.hpp"

#define NARROW_NAV_TIMEOUT 10*60 //10 min
#define CHECK_ANCHOR_POINT_TIMEOUT 10 //10 s
#define SHOW_BY_MAP false
#define DEBUG_NARROW true

namespace navigator {

    class LaserFeatureROS : public rclcpp::Node {
    public:
        explicit LaserFeatureROS(std::shared_ptr<navigator::TwistPublisher>& publisher);

        ~LaserFeatureROS();

        void startgame();

        bool start_narrow_navigation();

        void finish_narrow_navigation();

        void notify_amr_exception(bool exception);

        bool check_anchor_point();

        void preparing_narrow_navigation(bool val);

        bool can_narrow_nav();

        void update_current_point(navigator::point_2d& point);

        void set_end_point(navigator::point_2d& point);

    private:
        //memeber function
        //Publish line segmentation message
        void publishMarkerMsg(const std::vector <gline> &, visualization_msgs::msg::Marker &marker_msg);

        void publishPointMarkerMsg(const std::vector<POINT>& Points, visualization_msgs::msg::Marker &marker_msg);

        //Start function, including reading files (prior map and other information)
        //load params
        void load_params();

        //Angle parameter
        void compute_bearing(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg);

        //Laser thread function (ROS node callback function), collects and processes laser,
		//and the processing frequency is based on the collection frequency
        void scanValues(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg);

        // line filter
        void lineFilter(const std::vector<line>& lines, const std::vector<gline>& glines,
                                         std::vector<line>& lines_out, std::vector<gline>& glines_out);

        void send_velocity(double linear_vel, double angular_vel);

        void parse_anchor_point(POINT& point, visualization_msgs::msg::Marker& marker_msg);

        void get_anchor_point(POINT& start, POINT& end, POINT& anchor_point, double& theta);

        void parse_robot_position(visualization_msgs::msg::Marker& marker_msg);

        void parse_point(POINT& point, visualization_msgs::msg::Marker& marker_msg);

        void coumpte_velocity(POINT& anchor_point, double angle, double& linear_vel, double& angular_vel);

        void convert_to_map_coordinate(visualization_msgs::msg::Marker& marker_msg);

        void init_tf();

        void acquire_point_lock();
        void release_point_lock();
        void get_current_point(navigator::point_2d& point);
        void get_end_point(navigator::point_2d& point);
        void adjust_local_narrow_path(POINT& start, POINT& end);

    private:
        //Parameter information laser
        bool com_bearing_flag;
        bool show_lines_;
        bool show_pointCloud_;
        double m_startAng;
        double m_AngInc;
        LineFeature line_feature_;
        POINT path_start;
        POINT path_end;
        POINT anchor_point;
        POINT base_point;

        // filter param
        // smaller than min_ will be filter
        // bigger than max_ will be filter
        double angle_filter_min_;
        double angle_filter_max_;
        double distance_filter_min_;
        double distance_filter_max_;
        double thresh_slope_;

        std::string frame_id_;
        std::string scan_topic_;

        //ROS
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr filter_point_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_path_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr anchor_point_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr robot_position_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr point_publisher_;
        std::shared_ptr<navigator::TwistPublisher> vel_publisher_;
        std::mutex check_mtx_;
        std::condition_variable check_cv_;
        bool narrow_navigating_;
        bool checking_anchor_point_;
        bool amr_exception_;
        bool preparing_narrow_navigation_;
        bool narrow_nav_ready_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        navigator::NarrowDrawer drawer_;
        std::mutex point_mtx_;
        navigator::point_2d current_point_;
        navigator::point_2d end_point_;
    };
}
#endif //NARROW_LOCAL_DEMO_LASER_FEATURE_ROS_H
