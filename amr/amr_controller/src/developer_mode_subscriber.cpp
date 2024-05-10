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
  RCLCPP_INFO(logger_,"subscribe callback");
  int16_t debug_msg = msg->data;
  send_debug_message(debug_msg);
}

void DeveloperModeSubscriber::send_debug_message(int msg)
{
  RCLCPP_INFO(logger_,"send_debug_message = %s", StringUtil::msg_to_string(msg).c_str());
  switch((DEBUG_MSG)msg) {
    case DEBUG_MSG::Init_AMR:
      state_machine_->init_amr();
      break;
    case DEBUG_MSG::Release_AMR:
      state_machine_->release_amr();
      break;
    case DEBUG_MSG::ME:
      state_machine_->process_cmd(Message::ME, nullptr, 0);
      break;
    case DEBUG_MSG::AE:
      state_machine_->process_cmd(Message::AE, nullptr, 0);
      break;
    case DEBUG_MSG::ME_Finish:
      state_machine_->process_event(Message::ME_FINISH);
      break;
    case DEBUG_MSG::AE_Finish:
      state_machine_->process_event(Message::AE_FINISH);
      break;
    case DEBUG_MSG::ME_Completed:
      state_machine_->me_completed();
      break;
    case DEBUG_MSG::Pause:
      state_machine_->process_event(Message::PAUSE);
      break;
    case DEBUG_MSG::Resume:
      state_machine_->process_event(Message::RESUME);
      break;
    case DEBUG_MSG::Cancel:
      state_machine_->process_event(Message::CANCEL);
      break;
    case DEBUG_MSG::P2PNav_Finish:
      state_machine_->process_event(Message::P2PNAV_FINISH);
      break;
     case DEBUG_MSG::FollowPath_Finish:
      state_machine_->process_event(Message::FOLLOW_PATH_FINISH);
      break;
     case DEBUG_MSG::Low_Power:
      state_machine_->process_event(Message::LOW_POWER);
      break;
     case DEBUG_MSG::Normal_Power:
      state_machine_->process_event(Message::NORMAL_POWER);
      break;
     case DEBUG_MSG::Return_Charging:
      state_machine_->process_cmd(Message::RETURN_CHARGING, nullptr, 0);
      break;
     case DEBUG_MSG::Return_Charging_Finish:
      state_machine_->process_event(Message::RETURN_CHARGING_FINISH);
      break;
     case DEBUG_MSG::AMR_Exception:
     {
      int error_code = 1;//this is test error code
      state_machine_->process_event(Message::AMR_EXCEPTION, error_code);
      break;
     }
     case DEBUG_MSG::AMR_Normal:
      state_machine_->process_event(Message::AMR_NORMAL);
      break;
    default:
      RCLCPP_ERROR(logger_,"Not support debug message = %d", msg);
      break;
  }
}

void DeveloperModeSubscriber::set_developer_mode(bool val)
{
  enable_developer_mode_ = val;
  if (enable_developer_mode_) {
    RCLCPP_INFO(logger_,"Enable developer mode");
  } else {
    RCLCPP_INFO(logger_,"Disable developer mode");
  }
}
} // namespace amr_controller
