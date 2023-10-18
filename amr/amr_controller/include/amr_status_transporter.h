/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AMR_STATUS_TRANSPORTER
#define AMR_CONTROLLER_AMR_STATUS_TRANSPORTER


#include "amr_interfaces/msg/amr_status.hpp"

#include "amr_interfaces/msg/wheel_status.hpp"
#include "amr_interfaces/msg/battery_info.hpp"

#include "low_power_manager.h"
#include <memory>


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

class AMRStatusTransporter
{
private:
  std::shared_ptr<LowPowerManager> lowpower_manager_;

  std::string target_frame_ = "map";
  std::string source_frame_ = "base_link";
  std::mutex mtx_;

  void wheel_status_callback(const amr_interfaces::msg::WheelStatus::SharedPtr msg);
  void battery_status_callback(const amr_interfaces::msg::BatteryInfo::SharedPtr msg);
  void init_publisher();
  void init_subscription();
  void send_amr_status(const amr_interfaces::msg::AMRStatus msg);

  void init_tf_subscriber();
  void convert_tf_to_pose();
  void update_amr_pose();
  bool is_pose_change();
  bool is_equal(double a, double b);
  void publish_amr_status();

public:
  void notify_exception_event(bool exception, int error_code = 0);
  void send_amr_state_changed(int state);
  void notify_chassis_work();
  void update_map();
  AMRStatusTransporter();
  ~AMRStatusTransporter();
  amr_interfaces::msg::AMRStatus message_;
};

}

#endif