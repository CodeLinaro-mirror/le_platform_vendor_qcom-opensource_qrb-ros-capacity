/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_status_transporter.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "message.h"

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using namespace std::chrono_literals;

namespace amr_controller
{
AMRStatusTransporter::AMRStatusTransporter(
  std::shared_ptr<LowPowerManager> & lowpower_manager, const rclcpp::NodeOptions & options)
: Node("amr_status_transporter", options),
  lowpower_manager_(lowpower_manager)
{
  init_subscription();
  init_tf_subscriber();
  init_publisher();
}

AMRStatusTransporter::~AMRStatusTransporter()
{
}

void AMRStatusTransporter::init_publisher()
{
  pub_ = create_publisher<amr_interfaces::msg::AMRStatus>("amr_status", 10);

  charger_pub_ = create_publisher<ChargerCmd>("charger_cmd", 10);

  pub_timer_ = this->create_wall_timer(
     3s, std::bind(&AMRStatusTransporter::publish_amr_status, this));
}

void AMRStatusTransporter::init_subscription()
{
  using namespace std::placeholders;
  wheel_sub_ = create_subscription<amr_interfaces::msg::WheelStatus>(
    "wheel_status", 10, std::bind(&AMRStatusTransporter::wheel_status_callback, this, _1));
  battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
    "battery", 10, std::bind(&AMRStatusTransporter::battery_status_callback, this, _1));
  pose_sub_ = create_subscription<PoseStamped>(
    "amr_pose", 10, std::bind(&AMRStatusTransporter::pose_changed_callback, this, _1));
}

void AMRStatusTransporter::notify_exception_event(bool exception, int error_code)
{
  message_.header.stamp = get_clock()->now();
  message_.amr_exception = exception;
  message_.error_code = error_code;
  message_.status_change_id = (int)StatusID::AMR_Exception;
  send_amr_status(message_);
}

void AMRStatusTransporter::send_amr_status(const amr_interfaces::msg::AMRStatus msg)
{
  if (active_) {
    pub_->publish(msg);
  }
}

void AMRStatusTransporter::publish_amr_status()
{
  message_.status_change_id = (int)StatusID::ALL;
  send_amr_status(message_);
}

void AMRStatusTransporter::wheel_status_callback(
      const amr_interfaces::msg::WheelStatus::SharedPtr msg)
{
  message_.mileage = msg->mileage;
  message_.status_change_id = (int)StatusID::Wheel;
  send_amr_status(message_);
}

void AMRStatusTransporter::update_map(OccupancyGrid map)
{
  message_.status_change_id = (int)StatusID::Map;
  message_.map = map;
  send_amr_status(message_);
}

void AMRStatusTransporter::send_amr_state_changed(int state)
{
  message_.status_change_id = (int)StatusID::State_Machine;
  message_.current_state = state;
  if (state == AMRStateMachine::IN_ACTIVE) {
    active_ = false;
  } else if (state == AMRStateMachine::IDLE) {
    active_ = true;
  }

  send_amr_status(message_);
}

void AMRStatusTransporter::init_tf_subscriber()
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
     1s, std::bind(&AMRStatusTransporter::convert_tf_to_pose, this));
}

void AMRStatusTransporter::convert_tf_to_pose()
{
  std::unique_lock<std::mutex> lck(mtx_);
  try {
    // get the transforstamped that pose change from radar coordinate to map coordinate.
    geometry_msgs::msg::TransformStamped t =
        tf_buffer_->lookupTransform(target_frame_, source_frame_, tf2::TimePointZero);

    // transform the robot center pose from radar coordinate to map coordinate.
    PoseStamped pose = tf_buffer_->transform(source_pose_, target_frame_, std::chrono::seconds(10));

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

    RCLCPP_DEBUG(logger_, "transform pose(%f, %f, %f, %f, %f, %f, %f)",
                target_pose_.pose.position.x,
                target_pose_.pose.position.y,
                target_pose_.pose.position.z,
                target_pose_.pose.orientation.x,
                target_pose_.pose.orientation.y,
                target_pose_.pose.orientation.z,
                target_pose_.pose.orientation.w);

    RCLCPP_DEBUG(logger_, "transform pose: header:(%d, %s)",
                target_pose_.header.stamp, target_pose_.header.frame_id.c_str());

    tf_working_ = true;
    update_amr_pose(target_pose_);
    last_pose_ = target_pose_;
  } catch (const tf2::TransformException& ex) {
    if ((count_ % 60) == 0) {
      RCLCPP_ERROR(logger_, "Could not transform %s to %s: %s",
         source_frame_.c_str(), target_frame_.c_str(), ex.what());
    }
    tf_working_ = false;
    count_++;
    return;
  }
}

void AMRStatusTransporter::update_amr_pose(PoseStamped& pose)
{
  RCLCPP_DEBUG(logger_, "update_amr_pose");
  message_.status_change_id = (int)StatusID::Pose;
  message_.current_pose = pose;
  send_amr_status(message_);
}

bool AMRStatusTransporter::is_pose_change()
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

bool AMRStatusTransporter::is_equal(double a, double b)
{
  double delta = fabs(a - b);
  if (delta < 0.01) {
    return true;
  }
  return false;
}

void AMRStatusTransporter::pose_changed_callback(
      const PoseStamped::SharedPtr pose)
{
  std::unique_lock<std::mutex> lck(mtx_);
  target_pose_.pose.position.x = pose->pose.position.x;
  target_pose_.pose.position.y = pose->pose.position.y;
  target_pose_.pose.position.z = pose->pose.position.z;
  target_pose_.pose.orientation.x = pose->pose.orientation.x;
  target_pose_.pose.orientation.y = pose->pose.orientation.y;
  target_pose_.pose.orientation.z = pose->pose.orientation.z;
  target_pose_.pose.orientation.w = pose->pose.orientation.w;
  target_pose_.header.stamp = pose->header.stamp;
  target_pose_.header.frame_id = pose->header.frame_id;
  if (!tf_working_) {
    RCLCPP_INFO(logger_, "Update AMR pose(%f, %f, %f, %f, %f, %f, %f)",
                target_pose_.pose.position.x,
                target_pose_.pose.position.y,
                target_pose_.pose.position.z,
                target_pose_.pose.orientation.x,
                target_pose_.pose.orientation.y,
                target_pose_.pose.orientation.z,
                target_pose_.pose.orientation.w);
    update_amr_pose(target_pose_);
  }
}

void AMRStatusTransporter::battery_status_callback(
      const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
  message_.status_change_id = (int)StatusID::Battery_Level;
  message_.header = msg->header;
  float voltage = msg->voltage;
  float current = msg->current;
  uint8_t state = msg->power_supply_status;

  RCLCPP_INFO(logger_, "battery changed voltage=%.2f, current=%.2f, state=%d", voltage, current, state);
  if (voltage != 0) {
    lowpower_manager_->notify_battery_changed(voltage);
  }
  if (state != 0) {
    lowpower_manager_->notify_charging_state_changed(state);
  }
  //TODO
  //send_amr_status(message_);
}

void AMRStatusTransporter::start_charging()
{
  RCLCPP_INFO(logger_, "Start charging");
  ChargerCmd msg;
  msg.cmd == ChargerCmd::START_CHARGING;
  charger_pub_->publish(msg);
}

void AMRStatusTransporter::stop_charging()
{
  RCLCPP_INFO(logger_, "Stop charging");
  ChargerCmd msg;
  msg.cmd == ChargerCmd::STOP_CHARGING;
  charger_pub_->publish(msg);
}
}