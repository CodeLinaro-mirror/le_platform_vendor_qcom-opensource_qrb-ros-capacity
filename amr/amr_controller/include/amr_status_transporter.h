/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AMR_STATUS_TRANSPORTER
#define AMR_CONTROLLER_AMR_STATUS_TRANSPORTER

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/msg/amr_status.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "amr_interfaces/msg/wheel_status.hpp"
#include "amr_interfaces/msg/battery_info.hpp"
#include "qti_amr_ros2_control_interfaces/msg/charger_cmd.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Quaternion.h"
#include "low_power_manager.h"
#include <memory>

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using ChargerCmd = qti_amr_ros2_control_interfaces::msg::ChargerCmd;

namespace amr_controller
{
class LowPowerManager;

/**
 * @enum amr_controller::StatusID
 * @desc Enum class representing the changed status.
 */
enum class StatusID
{
  ALL = 0, //all items need be updated
  AMR_Exception = 1, //AMR happens an exception or restores to normal
  Battery_Level = 2, //Battery level of AMR is changed
  Map = 3, //New mapping
  Pose = 4, //Pose of AMR is changed
  State_Machine = 5, //State of AMR is changed
  Wheel = 6 //The linear or angular velocities of wheels is changed
};

class AMRStatusTransporter : public rclcpp::Node
{
private:
  rclcpp::Publisher<amr_interfaces::msg::AMRStatus>::SharedPtr pub_;
  rclcpp::Publisher<ChargerCmd>::SharedPtr charger_pub_;
  rclcpp::Subscription<amr_interfaces::msg::WheelStatus>::SharedPtr wheel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_;
  std::shared_ptr<LowPowerManager> lowpower_manager_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string target_frame_ = "map";
  std::string source_frame_ = "base_link";
  PoseStamped source_pose_;
  PoseStamped target_pose_;
  PoseStamped last_pose_;
  rclcpp::TimerBase::SharedPtr timer_{ nullptr };
  rclcpp::TimerBase::SharedPtr pub_timer_{ nullptr };
  std::mutex mtx_;
  bool active_ = false;
  bool tf_working_;
  uint64_t count_;

  rclcpp::Logger logger_{ rclcpp::get_logger("amr_status_transporter") };

  void wheel_status_callback(const amr_interfaces::msg::WheelStatus::SharedPtr msg);
  void init_publisher();
  void init_subscription();
  void send_amr_status(const amr_interfaces::msg::AMRStatus msg);

  void init_tf_subscriber();
  void convert_tf_to_pose();
  void update_amr_pose(PoseStamped& pose);
  bool is_pose_change();
  bool is_equal(double a, double b);
  void publish_amr_status();
  void pose_changed_callback(const PoseStamped::SharedPtr pose);
  void battery_status_callback(const sensor_msgs::msg::BatteryState::SharedPtr msg);

public:
  void notify_exception_event(bool exception, int error_code = 0);
  void send_amr_state_changed(int state);
  void update_map(OccupancyGrid map);
  void stop_charging();
  void start_charging();
  AMRStatusTransporter(std::shared_ptr<LowPowerManager> & lowpower_manager,
           const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~AMRStatusTransporter();
  amr_interfaces::msg::AMRStatus message_;
};

}

#endif