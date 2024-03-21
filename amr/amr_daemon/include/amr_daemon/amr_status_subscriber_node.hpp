/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_DAEMON_AMR_STATUS_SUBSCRIBER_NODE_HPP_
#define AMR_DAEMON_AMR_STATUS_SUBSCRIBER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/msg/amr_status.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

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
    rclcpp::Logger logger_{ rclcpp::get_logger("amr_status_subscriber_node") };

    void init_subscriber();
    void topic_callback(const amr_interfaces::msg::AMRStatus::SharedPtr);
    void update_amr_status_info(const amr_interfaces::msg::AMRStatus::SharedPtr);
    void convert_pose_to_2d_point(geometry_msgs::msg::PoseStamped& pose, point_2d& point);
    void print_amr_status();
    void print_amr_status_changed(uint8_t change_id);
};

}

#endif  // AMR_DAEMON_AMR_STATUS_SUBSCRIBER_NODE_HPP_