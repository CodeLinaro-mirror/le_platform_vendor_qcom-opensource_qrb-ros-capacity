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
using namespace std::chrono_literals;
using namespace std::placeholders;

namespace amr_daemon
{
AMRStatusSubscriberNode::AMRStatusSubscriberNode() : Node(node_name)
{
  RCLCPP_INFO(this->get_logger(), "Creating");
  init_subscriber();
  init_tf_subscriber();
  init_publisher();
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

void AMRStatusSubscriberNode::init_tf_subscriber()
{
  std::unique_lock<std::mutex> lck(mtx_);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  tf2::Quaternion q;
  q.setRPY(0.0f, 0.0f, 0.0f); // yaw, pitch, roll

  // The center pose of the robot in the radar coordinate system.
  // if source_pose set header.stamp, the tf transform will error.
  source_pose_.pose.position.x = 0.0;
  source_pose_.pose.position.y = 0.0;
  source_pose_.pose.position.z = 0.0;
  source_pose_.pose.orientation.x = q.x();
  source_pose_.pose.orientation.y = q.y();
  source_pose_.pose.orientation.z = q.z();
  source_pose_.pose.orientation.w = q.w();
  source_pose_.header.frame_id = source_frame_;

  // the center pose of robot in the map corrdinate system.
  target_pose_.pose.position.x = 0.0;
  target_pose_.pose.position.y = 0.0;
  target_pose_.pose.position.z = 0.0;
  target_pose_.pose.orientation.x = q.w();
  target_pose_.pose.orientation.y = q.y();
  target_pose_.pose.orientation.z = q.z();
  target_pose_.pose.orientation.w = q.w();
  target_pose_.header.stamp = this->now();
  target_pose_.header.frame_id = target_frame_;

  timer_ = this->create_wall_timer(
     1s, std::bind(&AMRStatusSubscriberNode::convert_tf_to_pose, this));
}

void AMRStatusSubscriberNode::convert_tf_to_pose()
{
  std::unique_lock<std::mutex> lck(mtx_);
  try {
    // get the transforstamped that pose change from radar coordinate to map coordinate.
    geometry_msgs::msg::TransformStamped t =
        tf_buffer_->lookupTransform(target_frame_, source_frame_, tf2::TimePointZero);

    // transform the robot center pose from radar coordinate to map coordinate.
    geometry_msgs::msg::PoseStamped pose =
        tf_buffer_->transform(source_pose_, target_frame_, std::chrono::seconds(10));

    if (target_pose_.header.stamp == pose.header.stamp) {
      return;
    }

    target_pose_.pose.position.x = pose.pose.position.x;
    target_pose_.pose.position.y = pose.pose.position.y;
    target_pose_.pose.position.z = pose.pose.position.z;
    target_pose_.pose.orientation.x = pose.pose.orientation.x;
    target_pose_.pose.orientation.y = pose.pose.orientation.y;
    target_pose_.pose.orientation.z = pose.pose.orientation.z;
    target_pose_.pose.orientation.w = pose.pose.orientation.w;
    target_pose_.header.stamp = pose.header.stamp;
    target_pose_.header.frame_id = pose.header.frame_id;
    if (!is_pose_change()) {
      return;
    }

    RCLCPP_DEBUG(this->get_logger(), "transform pose(%f, %f, %f, %f, %f, %f, %f)",
                target_pose_.pose.position.x,
                target_pose_.pose.position.y,
                target_pose_.pose.position.z,
                target_pose_.pose.orientation.x,
                target_pose_.pose.orientation.y,
                target_pose_.pose.orientation.z,
                target_pose_.pose.orientation.w);

    RCLCPP_DEBUG(this->get_logger(), "transform pose: header:(%d, %s)",
                target_pose_.header.stamp, target_pose_.header.frame_id.c_str());

    update_amr_pose(target_pose_);
    last_pose_ = target_pose_;
  } catch (const tf2::TransformException& ex) {
     RCLCPP_ERROR(this->get_logger(), "Could not transform %s to %s: %s",
         source_frame_.c_str(), target_frame_.c_str(), ex.what());
    return;
  }
}

void AMRStatusSubscriberNode::update_amr_pose(const geometry_msgs::msg::PoseStamped pose)
{
  RCLCPP_DEBUG(this->get_logger(), "update_amr_pose");
  pub_->publish(pose);
}

bool AMRStatusSubscriberNode::is_pose_change()
{
  if (is_equal(target_pose_.pose.position.x, last_pose_.pose.position.x) &&
      is_equal(target_pose_.pose.position.y, last_pose_.pose.position.y) &&
      is_equal(target_pose_.pose.position.z, last_pose_.pose.position.z) &&
      is_equal(target_pose_.pose.orientation.x, last_pose_.pose.orientation.x) &&
      is_equal(target_pose_.pose.orientation.y, last_pose_.pose.orientation.y) &&
      is_equal(target_pose_.pose.orientation.z, last_pose_.pose.orientation.z) &&
      is_equal(target_pose_.pose.orientation.w, last_pose_.pose.orientation.w)) {
        return false;
  }
  return true;
}

bool AMRStatusSubscriberNode::is_equal(double a, double b)
{
  double delta = fabs(a - b);
  if (delta < 0.01) {
    return true;
  }
  return false;
}

void AMRStatusSubscriberNode::init_publisher()
{
  pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("amr_pose", 10);
}
}