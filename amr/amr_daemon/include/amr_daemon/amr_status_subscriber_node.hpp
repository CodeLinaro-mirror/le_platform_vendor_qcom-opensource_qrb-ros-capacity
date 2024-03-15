/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_DAEMON_AMR_STATUS_SUBSCRIBER_NODE_HPP_
#define AMR_DAEMON_AMR_STATUS_SUBSCRIBER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/msg/amr_status.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Quaternion.h"

using AMRStatus = amr_interfaces::msg::AMRStatus;

namespace amr_daemon
{

class AMRStatusSubscriberNode : public rclcpp::Node
{
  public:
    AMRStatusSubscriberNode();
    ~AMRStatusSubscriberNode();

    void register_amr_status_cb(amr_status_changed_func_t cb);
    void register_amr_motion_path_cb(motion_pose_changed_func_t cb);
    void amr_pose_changed(geometry_msgs::msg::PoseStamped& pose);

    nav_msgs::msg::OccupancyGrid* get_map();

    void get_amr_pose(geometry_msgs::msg::PoseStamped& pose);

    AMRStatus* get_status_info();

  private:
    rclcpp::Subscription<AMRStatus>::SharedPtr subscriber_;
    amr_status_changed_func_t amr_status_cb_ = nullptr;
    motion_pose_changed_func_t amr_pose_cb_ = nullptr;
    AMRStatus* status_info_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::string target_frame_ = "map";
    std::string source_frame_ = "base_link";
    geometry_msgs::msg::PoseStamped source_pose_;
    geometry_msgs::msg::PoseStamped target_pose_;
    geometry_msgs::msg::PoseStamped last_pose_;
    rclcpp::TimerBase::SharedPtr timer_{ nullptr };
    std::mutex mtx_;

    rclcpp::Logger logger_{ rclcpp::get_logger("amr_status_subscriber_node") };

    void init_subscriber();
    void topic_callback(const amr_interfaces::msg::AMRStatus::SharedPtr);
    void update_amr_status_info(const amr_interfaces::msg::AMRStatus::SharedPtr);
    void convert_pose_to_2d_point(geometry_msgs::msg::PoseStamped& pose, point_2d& point);
    void print_amr_status();
    void print_amr_status_changed(uint8_t change_id);

    void init_publisher();
    void init_tf_subscriber();
    void convert_tf_to_pose();
    void update_amr_pose(const geometry_msgs::msg::PoseStamped pose);
    bool is_pose_change();
    bool is_equal(double a, double b);
};
}
#endif  // AMR_DAEMON_AMR_STATUS_SUBSCRIBER_NODE_HPP_