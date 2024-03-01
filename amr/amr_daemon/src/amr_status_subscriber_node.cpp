/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/amr_status_subscriber_node.hpp"

constexpr char const * node_name = "amr_status_subscribe";
constexpr char const * topic_name = "amr_status";

namespace amr_daemon
{

using namespace std::placeholders;

AMRStatusSubscriberNode::AMRStatusSubscriberNode() : Node(node_name)
{
  RCLCPP_INFO(this->get_logger(), "Creating");
  init_subscriber();
}

AMRStatusSubscriberNode::~AMRStatusSubscriberNode()
{
  RCLCPP_INFO(this->get_logger(), "Destroying");
}

void AMRStatusSubscriberNode::register_amr_status_cb(amr_status_changed_func_t cb)
{
  RCLCPP_INFO(this->get_logger(), "register_amr_status_cb");
  amr_status_cb_ = cb;
}

void AMRStatusSubscriberNode::register_amr_motion_path_cb(motion_pose_changed_func_t cb)
{
  RCLCPP_INFO(this->get_logger(), "register_amr_motion_path_cb");
  amr_pose_cb_ = cb;
}

nav_msgs::msg::OccupancyGrid * AMRStatusSubscriberNode::get_map()
{
  return & (status_info_->map);
}

void AMRStatusSubscriberNode::get_amr_pose(geometry_msgs::msg::PoseStamped& pose)
{
  pose = status_info_->current_pose;
}

AMRStatus * AMRStatusSubscriberNode::get_status_info()
{
  return status_info_;
}

void AMRStatusSubscriberNode::init_subscriber()
{
  subscriber_ = create_subscription<amr_interfaces::msg::AMRStatus>(
    topic_name, 10, std::bind(&AMRStatusSubscriberNode::topic_callback, this, _1));

  status_info_ = new AMRStatus();
}

void AMRStatusSubscriberNode::topic_callback(const amr_interfaces::msg::AMRStatus::SharedPtr msg)
{
  if (amr_status_cb_ != nullptr) {
    uint8_t change_id = msg->status_change_id;
    if ((change_id != (uint8_t)StatusID::Pose) ||
        (change_id != (uint8_t)StatusID::ALL)) {
      amr_status_cb_(*msg);
    }
  } else {
    RCLCPP_DEBUG(this->get_logger(), "topic_callback: amr_status_cb_ is nullptr");
  }

  update_amr_status_info(msg);
}

void AMRStatusSubscriberNode::amr_pose_changed(geometry_msgs::msg::PoseStamped& pose)
{
  if (amr_pose_cb_ != nullptr) {
    amr_pose_cb_(pose);
  } else {
    RCLCPP_DEBUG(this->get_logger(), "topic_callback: amr_pose_cb_ is nullptr");
  }
}

void AMRStatusSubscriberNode::update_amr_status_info(const amr_interfaces::msg::AMRStatus::SharedPtr msg)
{
  if (!((msg->status_change_id == (uint8_t)StatusID::Pose) ||
      (msg->status_change_id == (uint8_t)StatusID::ALL))) {
    RCLCPP_INFO(this->get_logger(), "topic_callback: status_change_id: %s",
             StringUtil::status_id_to_string(msg->status_change_id).c_str());
  }

  switch ((amr_daemon::StatusID)msg->status_change_id) {
    case amr_daemon::StatusID::AMR_Exception: {
            status_info_->amr_exception = msg->amr_exception;
            status_info_->error_code = msg->error_code;
            status_info_->header.stamp = msg->header.stamp;
            RCLCPP_INFO(this->get_logger(), "update_amr_status_info: AMR_Exception");
            break;
    }
    case amr_daemon::StatusID::Battery_Level: {
            status_info_->battery_level = msg->battery_level;
            status_info_->header.stamp = msg->header.stamp;
            RCLCPP_DEBUG(this->get_logger(), "update_amr_status: Battery_Level");
            break;
    }
    case amr_daemon::StatusID::Map: {
            status_info_->map = msg->map;
            status_info_->header.stamp = msg->header.stamp;
            RCLCPP_DEBUG(this->get_logger(), "update_amr_status: Map");
            break;
    }
    case amr_daemon::StatusID::Pose: {
            status_info_->current_pose = msg->current_pose;
            status_info_->header.stamp = msg->header.stamp;
            amr_pose_changed(msg->current_pose);
            RCLCPP_DEBUG(this->get_logger(), "update_amr_status: Pose");
            break;
    }
    case amr_daemon::StatusID::State_Machine: {
            status_info_->current_state = msg->current_state;
            status_info_->header.stamp = msg->header.stamp;
            RCLCPP_INFO(this->get_logger(), "update_amr_status: State_machine");
            break;
    }
    case amr_daemon::StatusID::Wheel: {
            status_info_->mileage = msg->mileage;

            status_info_->linear_vel = msg->linear_vel;
            status_info_->linear_acc = msg->linear_acc;
            status_info_->angular_vel = msg->angular_vel;
            status_info_->angular_acc = msg->angular_acc;
            RCLCPP_DEBUG(this->get_logger(), "update_amr_status: Wheel");
            break;
    }
    case amr_daemon::StatusID::ALL: {
            status_info_->amr_exception = msg->amr_exception;
            status_info_->error_code = msg->error_code;
            status_info_->battery_level = msg->battery_level;
            status_info_->map = msg->map;
            //status_info_->current_pose = msg->current_pose;
            status_info_->header.stamp = msg->header.stamp;
            status_info_->current_state = msg->current_state;
            status_info_->header.stamp = msg->header.stamp;
            status_info_->linear_vel = msg->linear_vel;
            status_info_->linear_acc = msg->linear_acc;
            status_info_->angular_vel = msg->angular_vel;
            status_info_->angular_acc = msg->angular_acc;
            status_info_->mileage = msg->mileage;
            status_info_->header.stamp = msg->header.stamp;
            RCLCPP_DEBUG(this->get_logger(), "update_amr_status: all");
            break;
    }
  }
}
}