/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/amr_status_subscriber_node.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "tf2/transform_datatypes.h"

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

  point_2d point;
  convert_pose_to_2d_point(pose, point);
  RCLCPP_INFO(logger_, "Get AMR pose(%lf, %lf, %lf)", point.x, point.y, point.angle);
}

AMRStatus * AMRStatusSubscriberNode::get_status_info()
{
  print_amr_status();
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
    if (!((change_id == (uint8_t)StatusID::Pose) ||
          (change_id == (uint8_t)StatusID::ALL))) {
      amr_status_cb_(*msg);
      print_amr_status_changed(change_id);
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
  point_2d point;
  convert_pose_to_2d_point(pose, point);
  RCLCPP_INFO(logger_, "AMR pose(%lf, %lf, %lf) is changed", point.x, point.y, point.angle);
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
            status_info_->current_state = msg->current_state;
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

void AMRStatusSubscriberNode::convert_pose_to_2d_point(geometry_msgs::msg::PoseStamped& pose, point_2d& point)
{
  point.x = pose.pose.position.x;
  point.y = pose.pose.position.y;
  tf2::Quaternion quat(pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
                       pose.pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3 m(quat);
  m.getRPY(roll, pitch, yaw);
  //dwa uses radians
  point.angle = yaw;
}

void AMRStatusSubscriberNode::print_amr_status()
{
  point_2d point;
  convert_pose_to_2d_point(status_info_->current_pose, point);
  RCLCPP_INFO(logger_, "Get AMR status,exception(state=%d,error_code=%d),"
                       "battery(%d),"
                       "map(w=%f,h=%f,r=%f),"
                       "pose(%lf,%lf,%lf),"
                       "state(%d),"
                       "linear_vel(%lf,%lf,%lf),"
                       "linear_acc(%lf,%lf,%lf),"
                       "angular_vel(%lf,%lf,%lf),"
                       "angular_acc(%lf,%lf,%lf),"
                       "mileage(%f)",
                       status_info_->amr_exception, status_info_->error_code,
                       status_info_->battery_level,
                       status_info_->map.info.width, status_info_->map.info.height, status_info_->map.info.resolution,
                       point.x, point.y, point.angle,
                       status_info_->current_state,
                       status_info_->linear_vel.x, status_info_->linear_vel.y, status_info_->linear_vel.z,
                       status_info_->linear_acc.x, status_info_->linear_acc.y, status_info_->linear_acc.z,
                       status_info_->angular_vel.x, status_info_->angular_vel.y, status_info_->angular_vel.z,
                       status_info_->angular_acc.x, status_info_->angular_acc.y, status_info_->angular_acc.z,
                       status_info_->mileage);
}

void AMRStatusSubscriberNode::print_amr_status_changed(uint8_t change_id)
{
  point_2d point;
  convert_pose_to_2d_point(status_info_->current_pose, point);
  RCLCPP_INFO(logger_, "AMR status changed,change_id(%d),exception(state=%d,error_code=%d),"
                       "battery(%d),"
                       "map(w=%f,h=%f,r=%f),"
                       "pose(%lf,%lf,%lf),"
                       "state(%d),"
                       "linear_vel(%lf,%lf,%lf),"
                       "linear_acc(%lf,%lf,%lf),"
                       "angular_vel(%lf,%lf,%lf),"
                       "angular_acc(%lf,%lf,%lf),"
                       "mileage(%f)",
                       change_id, status_info_->amr_exception, status_info_->error_code,
                       status_info_->battery_level,
                       status_info_->map.info.width, status_info_->map.info.height, status_info_->map.info.resolution,
                       point.x, point.y, point.angle,
                       status_info_->current_state,
                       status_info_->linear_vel.x, status_info_->linear_vel.y, status_info_->linear_vel.z,
                       status_info_->linear_acc.x, status_info_->linear_acc.y, status_info_->linear_acc.z,
                       status_info_->angular_vel.x, status_info_->angular_vel.y, status_info_->angular_vel.z,
                       status_info_->angular_acc.x, status_info_->angular_acc.y, status_info_->angular_acc.z,
                       status_info_->mileage);
}
}