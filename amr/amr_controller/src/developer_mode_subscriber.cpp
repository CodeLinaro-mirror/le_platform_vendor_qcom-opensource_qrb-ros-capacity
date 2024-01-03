/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "developer_mode_subscriber.h"

namespace amr_controller
{

DeveloperModeSubscriber::DeveloperModeSubscriber(
  std::shared_ptr<AMRStateMachine> & state_machine, const rclcpp::NodeOptions & options)
  : Node("developer_sub", options),
  state_machine_(state_machine)
{
  init_subscription();
}

DeveloperModeSubscriber::~DeveloperModeSubscriber()
{

}

void DeveloperModeSubscriber::init_subscription()
{
  using namespace std::placeholders;

  sub_ = this->create_subscription<std_msgs::msg::Int16>(
         "test", 10, std::bind(&DeveloperModeSubscriber::sub_callback, this, _1));
}

void DeveloperModeSubscriber::sub_callback(const std_msgs::msg::Int16::ConstSharedPtr msg)
{
  if (!enable_developer_mode_) {
     return;
  }
  RCLCPP_INFO(this->get_logger(),"subscribe callback");
  int16_t debug_msg = msg->data;
  send_debug_message(debug_msg);
}

void DeveloperModeSubscriber::send_debug_message(int msg)
{
  RCLCPP_INFO(this->get_logger(),"send_debug_message = %d", msg);
  switch((DEBUG_MSG)msg) {
    case DEBUG_MSG::InitAMR:
      state_machine_->init_amr();
      break;
    case DEBUG_MSG::ReleaseAMR:
      state_machine_->release_amr();
      break;
    case DEBUG_MSG::MECompleted:
      state_machine_->me_completed();
      break;
    case DEBUG_MSG::ProcessCmd:
    {
      //TODO:
      int cmd = 1;
      size_t len = 0;
      state_machine_->process_cmd(cmd, nullptr, len);
      break;
    }
    case DEBUG_MSG::ProcessSubCmd:
    {
      //TODO:
      int sub_cmd = 1;
      state_machine_->process_sub_cmd(sub_cmd);
      break;
    }
    case DEBUG_MSG::ProcessEvent:
    {//TODO:
      int event = 1;
      int error_code = 1;
      state_machine_->process_event(event, error_code);
      break;
     }
    default:
      RCLCPP_INFO(this->get_logger(),"Invalid debug message = %d", msg);
      break;
  }
}

void DeveloperModeSubscriber::set_developer_mode(bool val)
{
  enable_developer_mode_ = val;
}
} // namespace amr_controller
