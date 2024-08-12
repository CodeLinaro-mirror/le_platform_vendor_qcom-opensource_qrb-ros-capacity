// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_ros2_control/robot_base/odom_controller.hpp"

#include <fstream>
#include <utility>

#include "qti_amr_robot_base/odom_manager.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

using namespace std::placeholders;

namespace qti_amr_robot_control
{
namespace ros2_control
{
using OdomManager = robot_base::OdomManager;

OdomController::OdomController(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

#ifdef ODOM_DATA_TEST
static std::ofstream ofs_odom_f_;
#endif

void OdomController::run()
{
  RCLCPP_INFO(node_->get_logger(), "OdomController: start running...");

  tf_enable_ = node_->declare_parameter<bool>("motion_tf_enable", true);
  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 30);
  if (tf_enable_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
  }

  OdomManager::get_instance().register_speed_callback(
      std::bind(&OdomController::publish_odom_velocity, this, _1, _2, _3));
  OdomManager::get_instance().register_position_callback(
      std::bind(&OdomController::publish_odom_position, this, _1, _2, _3));

#ifdef ODOM_DATA_TEST
  ofs_odom_f_.open("odom.txt", std::ios::out);
#endif
}

void OdomController::publish_odom_velocity(float vx, float vz, timespec ts)
{
  nav_msgs::msg::Odometry odom{};

  odom.header.frame_id = "odom";
  odom.header.stamp.sec = ts.tv_sec;
  odom.header.stamp.nanosec = ts.tv_nsec;
  odom.child_frame_id = "base_footprint";

  if (0 == last_ts_.tv_sec && 0 == last_ts_.tv_nsec) {
    last_ts_ = ts;
    return;
  }

  double delta_ts = (ts.tv_sec - last_ts_.tv_sec) + (ts.tv_nsec - last_ts_.tv_nsec) / 1e9;
  if (delta_ts < 0) {
    RCLCPP_WARN(node_->get_logger(),
        "OdomController: timestamp less than last timestamp, will ignore this frame");
    return;
  }

  // calculate odom twist
  double angle = vz * delta_ts;
  double odom_vx = vx * std::cos(angle);
  double odom_vy = vx * std::sin(angle);

  odom.twist.twist.linear.x = odom_vx;
  odom.twist.twist.linear.y = odom_vy;
  odom.twist.twist.angular.z = vz;

  // calculate odom pose
  geometry_msgs::msg::Pose delta_pos{};
  delta_pos.position.x =
      (odom_vx * std::cos(last_angle_) - odom_vy * std::sin(last_angle_)) * delta_ts;
  delta_pos.position.y =
      (odom_vx * std::sin(last_angle_) + odom_vy * std::cos(last_angle_)) * delta_ts;
  odom.pose.pose.position.x = last_pos_.position.x + delta_pos.position.x;
  odom.pose.pose.position.y = last_pos_.position.y + delta_pos.position.y;

  tf2::Quaternion q;
  q.setRPY(0, 0, last_angle_);
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();

  if (vx == 0 && vz == 0) {
    // If the velocity is zero, it means that the error of the encoder will be relatively small,
    // and the data of the encoder will be considered more reliable
    memcpy(&odom.pose.covariance, EMPTY_POSE_COVARIANCE, sizeof(EMPTY_POSE_COVARIANCE));
    memcpy(&odom.twist.covariance, EMPTY_TWIST_COVARIANCE, sizeof(EMPTY_TWIST_COVARIANCE));
  } else {
    // If the velocity of the trolley is non-zero, considering the sliding error that may be
    // brought by the encoder in motion, the data of IMU is considered to be more reliable
    memcpy(&odom.pose.covariance, DEFAULT_POSE_COVARIANCE, sizeof(DEFAULT_POSE_COVARIANCE));
    memcpy(&odom.twist.covariance, DEFAULT_TWIST_COVARIANCE, sizeof(DEFAULT_TWIST_COVARIANCE));
  }

  if (tf_enable_) {
    // calculate transform
    geometry_msgs::msg::Transform tf{};
    tf.translation.x = odom.pose.pose.position.x;
    tf.translation.y = odom.pose.pose.position.y;
    tf.translation.z = odom.pose.pose.position.z;
    tf.rotation.x = q.x();
    tf.rotation.y = q.y();
    tf.rotation.z = q.z();
    tf.rotation.w = q.w();
    publish_tf(tf, ts);
  }

  odom_pub_->publish(odom);

  last_ts_ = ts;
  last_pos_ = odom.pose.pose;
  last_angle_ += angle;

#ifdef ODOM_DATA_TEST
  // print odom for mopcap test
  ofs_odom_f_.precision(14);
  ofs_odom_f_ << ts.tv_nsec * 0.000000001 + ts.tv_sec << '\t' << odom.pose.pose.position.x << '\t'
              << odom.pose.pose.position.y << '\t' << last_angle_ << std::endl;
#endif
}

void OdomController::publish_odom_position(float px, float pz, timespec ts)
{
  std::cout << "OdomController: position mode not implement" << std::endl;
}

void OdomController::publish_tf(const geometry_msgs::msg::Transform& tf, timespec ts)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom";
  transform.header.stamp.sec = ts.tv_sec;
  transform.header.stamp.nanosec = ts.tv_nsec;
  transform.child_frame_id = "base_footprint";

  transform.transform.translation = tf.translation;
  transform.transform.rotation = tf.rotation;
  tf_broadcaster_->sendTransform(transform);
}

}  // namespace ros2_control
}  // namespace qti_amr_robot_control
