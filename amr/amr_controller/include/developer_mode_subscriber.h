/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_DEV_MODE_SUB
#define AMR_CONTROLLER_DEV_MODE_SUB

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16.hpp"
#include "amr_state_machine.h"
#include <memory>

namespace amr_controller{
/**
 * @enum amr_controller::DEBUG_MSG
 * @desc Enum class representing debug message.
 */
enum class DEBUG_MSG
{
  InitAMR = 1,
  ReleaseAMR = 2,
  MECompleted = 3,
  ProcessCmd = 4,
  ProcessSubCmd = 5,
  ProcessEvent = 6,
};

class DeveloperModeSubscriber : public rclcpp::Node
{
private:
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr sub_;
  std::shared_ptr<AMRStateMachine> state_machine_;
  bool enable_developer_mode_;

  void sub_callback(const std_msgs::msg::Int16::ConstSharedPtr msg);
  void init_subscription();
  void send_debug_message(int event);

public:
  DeveloperModeSubscriber(
      std::shared_ptr<AMRStateMachine> & state_machine,
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DeveloperModeSubscriber();

  void set_developer_mode(bool val);
};
}
#endif