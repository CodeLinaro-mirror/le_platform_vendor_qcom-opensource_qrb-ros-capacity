/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
 
#include "amr_state_machine.h"
#include "auto_mapper_action_client.h"
#include "navigator_action_client.h"
#include "amr_status_transporter.h"
#include "message_queue.h"
#include "cmd_action_server.h"
#include <mutex>
#include <condition_variable>

#include <iostream>

using namespace std;
namespace amr_controller
{

AMRStateMachine::AMRStateMachine(std::mutex & mtx, std::condition_variable & cv, bool & success)
: sub_cmd_success_(&success),
  mtx_(&mtx),
  cv_(&cv)
{
  running_ = true;
  current_state_ = IN_ACTIVE;
  thread_handle_msg_ =
        std::make_shared<std::thread>(std::mem_fn(&AMRStateMachine::handle_msg), this);
  send_mapper_cmd_ = false;
  send_navigator_cmd_ = false;
}

AMRStateMachine::~AMRStateMachine()
{
  running_ = false;
  queue_.notify();
  if (thread_handle_msg_->joinable()) {
    thread_handle_msg_->join();
  }
}

void AMRStateMachine::init_amr()
{
  Message msg;
  msg.type = Message::INIT_AMR;
  queue_.push(msg);
}

void AMRStateMachine::release_amr()
{
  Message msg;
  msg.type = Message::RELEASE_AMR;
  queue_.push(msg);
}

void AMRStateMachine::me_completed()
{
  Message msg;
  msg.type = Message::ME_COMPLETED;
  queue_.push(msg);
}

void AMRStateMachine::process_cmd(int cmd, void* buffer, size_t len)
{
  Message msg;
  msg.type = cmd;
  msg.param = buffer;
  msg.len = len;
  queue_.push(msg);
}

void AMRStateMachine::process_sub_cmd(int cmd)
{
  Message msg;
  msg.type = cmd;
  queue_.push(msg);
}

void AMRStateMachine::process_event(int event, int error_code)
{
  Message msg;
  msg.type = event;
  msg.param = (void*) &error_code;
  queue_.push(msg);
}

void AMRStateMachine::handle_msg()
{
  Message msg;
  bool execute = true;
  while (running_) {
    queue_.wait(msg);
    execute = update_state(msg);
    if (!execute) {
      handle_failed(msg);
      continue;
    }
  }
}

bool AMRStateMachine::update_state(const Message& msg)
{
  RCLCPP_INFO(logger_,"update state: %s", Message::msg_to_string(msg.type).c_str());
  int last_state = current_state_;
  switch (msg.type) {
    case Message::INIT_AMR:
      if (current_state_ == AMRStateMachine::IN_ACTIVE) {
        if (!has_map_) {
          current_state_ = AMRStateMachine::IDLE;
        } else {
          current_state_ = AMRStateMachine::READY;
        }
      }
      break;
    case Message::RELEASE_AMR:
      if (current_state_ == AMRStateMachine::ON_AE) {
        auto_mapper_client_->cancel_goal();
      } else if (current_state_ == AMRStateMachine::ON_P2PNAV) {
        navigator_client_->cancel_goal(true);
      } else if (current_state_ == AMRStateMachine::ON_FOLLOW_PATH) {
        navigator_client_->cancel_goal(false);
      }
      current_state_ = AMRStateMachine::IN_ACTIVE;
      break;
    case Message::ME_COMPLETED:
      if (current_state_ != AMRStateMachine::ON_ME) {
        return false;
      }
      current_state_ = AMRStateMachine::ME_DONE;
      enter_me_done_state();
      break;
    case Message::ME:
      if (current_state_ != AMRStateMachine::IDLE &&
        current_state_ != AMRStateMachine::READY ) {
        return false;
      }
      current_state_ = AMRStateMachine::ON_ME;
      has_potential_cmd_ = false;
      enter_on_me_state();
      break;
    case Message::AE:
      if (current_state_ != AMRStateMachine::IDLE &&
        current_state_ != AMRStateMachine::READY ) {
        return false;
      }
      current_state_ = AMRStateMachine::ON_AE;
      has_potential_cmd_ = false;
      enter_on_ae_state();
      break;
    case Message::P2PNAV:
      if (current_state_ != AMRStateMachine::READY &&
          current_state_ != AMRStateMachine::FOLLOW_PATH_WAIT &&
          current_state_ != AMRStateMachine::P2PNAV_WAIT) {
        return false;
      }
      current_state_ = AMRStateMachine::ON_P2PNAV;
      has_potential_cmd_ = false;
      enter_on_p2p_state(msg);
      break;
    case Message::FOLLOW_PATH:
      if (current_state_ != AMRStateMachine::READY &&
          current_state_ != AMRStateMachine::P2PNAV_WAIT &&
          current_state_ != AMRStateMachine::FOLLOW_PATH_WAIT) {
        return false;
      }
      current_state_ = AMRStateMachine::ON_FOLLOW_PATH;
      has_potential_cmd_ = false;
      enter_on_follow_path_state(msg);
      break;
    case Message::AE_FINISH:
      if (current_state_ == AMRStateMachine::ON_AE ||
          current_state_ == AMRStateMachine::IDLE) {
          current_state_ = AMRStateMachine::READY;
        has_map_ = true;
      }
      break;
    case Message::ME_FINISH:
      if (current_state_ == AMRStateMachine::ME_DONE ||
          current_state_ == AMRStateMachine::IDLE) {
	      current_state_ = AMRStateMachine::READY;
        has_map_ = true;
      }
      break;
    case Message::P2PNAV_FINISH:
      if (current_state_ == AMRStateMachine::ON_P2PNAV) {
        current_state_ = AMRStateMachine::READY;
      }
      break;
    case Message::FOLLOW_PATH_FINISH:
      if (current_state_ == AMRStateMachine::ON_FOLLOW_PATH) {
        current_state_ = AMRStateMachine::READY;
      }
      break;
    case Message::LOW_POWER:
      if (current_state_ == AMRStateMachine::ON_ERROR) {
        enter_on_low_power_error_state();
        current_state_ = AMRStateMachine::ON_LOW_POWER_ERROR;
      } else if (current_state_ == AMRStateMachine::ON_AE) {
        current_state_ = AMRStateMachine::IDLE;
        enter_idle_state();
      } else if (current_state_ != AMRStateMachine::IN_ACTIVE &&
                 current_state_ != AMRStateMachine::ON_LOW_POWER &&
                 current_state_ != AMRStateMachine::LOW_POWER_CHARGING &&
                 current_state_ != AMRStateMachine::ON_LOW_POWER_ERROR) {
        current_state_ = AMRStateMachine::ON_LOW_POWER;
        enter_on_low_power_state();
      }
      break;
    case Message::NORMAL_POWER:
      if (current_state_ == AMRStateMachine::ON_LOW_POWER_ERROR) {
        enter_on_error_state();
        current_state_ = AMRStateMachine::ON_ERROR;
      } else if (current_state_ == AMRStateMachine::LOW_POWER_CHARGING) {
        current_state_ = AMRStateMachine::READY;
      }
      break;
    case Message::AMR_EXCEPTION:
      {
        if (current_state_ != AMRStateMachine::ON_LOW_POWER &&
            current_state_ != AMRStateMachine::LOW_POWER_CHARGING &&
            current_state_ != AMRStateMachine::ON_LOW_POWER_ERROR) {
           enter_on_error_state();
           current_state_ = AMRStateMachine::ON_ERROR;
        } else {
          enter_on_low_power_error_state();
          current_state_ = AMRStateMachine::ON_LOW_POWER_ERROR;
        }
        int error_code = *reinterpret_cast<const int *>(msg.param);
        amr_status_transporter_->notify_exception_event(true, error_code);
      }
      break;
    case Message::AMR_NORMAL:
      {
        if (current_state_ == AMRStateMachine::ON_ERROR) {
          current_state_ = AMRStateMachine::READY;
        } else if (current_state_ == AMRStateMachine::ON_LOW_POWER_ERROR) {
          current_state_ = AMRStateMachine::ON_LOW_POWER;
          enter_on_low_power_state();
        }
      amr_status_transporter_->notify_exception_event(false);
      }
      break;
    case Message::CANCEL:
      if (current_state_ == AMRStateMachine::ON_AE) {
        if (!has_map_) {
          enter_idle_state();
          current_state_ = AMRStateMachine::IDLE;
        } else {
          enter_ready_state();
          current_state_ = AMRStateMachine::READY;
        }
      } else if (current_state_ == AMRStateMachine::ON_FOLLOW_PATH ||
                 current_state_ == AMRStateMachine::ON_P2PNAV ||
                 current_state_ == AMRStateMachine::P2PNAV_WAIT ||
                 current_state_ == AMRStateMachine::FOLLOW_PATH_WAIT) {
        enter_ready_state();
        current_state_ = AMRStateMachine::READY;
      } else {
        return false;
      }
      sub_cmd_callback(true);
      break;
    case Message::PAUSE:
      if (current_state_ == AMRStateMachine::ON_FOLLOW_PATH) {
          current_state_ = AMRStateMachine::FOLLOW_PATH_WAIT;
        enter_follow_path_wait_state();
      } else if (current_state_ == AMRStateMachine::ON_P2PNAV) {
        current_state_ = AMRStateMachine::P2PNAV_WAIT;
        enter_p2p_wait_state();
      } else {
        return false;
      }
      sub_cmd_callback(true);
      break;
    case Message::RESUME:
      if (current_state_ == AMRStateMachine::FOLLOW_PATH_WAIT) {
        current_state_ = AMRStateMachine::ON_FOLLOW_PATH;
        navigator_client_->resume_goal(false);
      } else if (current_state_ == AMRStateMachine::P2PNAV_WAIT) {
        current_state_ = AMRStateMachine::ON_P2PNAV;
        navigator_client_->resume_goal(true);
      } else {
        return false;
      }
      sub_cmd_callback(true);
      break;
    case Message::RETURN_CHARGING_FINISH:
      if (current_state_ == AMRStateMachine::ON_LOW_POWER) {
        current_state_ = AMRStateMachine::LOW_POWER_CHARGING;
        navigator_client_->cancel_goal(true);
        amr_status_transporter_->notify_chassis_work();
      }
      break;
    default:
      break;
  }
  RCLCPP_INFO(logger_,"====current state:%d,last state:%d",current_state_, last_state);
  if (last_state != current_state_) {
    notify_state_machine_changed();
  }
  RCLCPP_INFO(logger_,"current state: %s, last state: %s",
           get_current_state().c_str(), state_to_string(last_state).c_str());
  return true;
}

void AMRStateMachine::notify_state_machine_changed()
{
  if (amr_status_transporter_ != nullptr) {
    amr_status_transporter_->send_amr_state_changed(current_state_);
    RCLCPP_INFO(logger_,"send_amr_state_changed:%s",
                get_current_state().c_str());
  } else {
    RCLCPP_WARN(logger_,"amr_status_transporter is nullptr");
  }
}

void AMRStateMachine::handle_failed(const Message& msg)
{
  switch (msg.type) {
    case Message::CANCEL:
    case Message::PAUSE:
    case Message::RESUME:
      sub_cmd_callback(false);
      break;
    default:
      break;
  }
}

void AMRStateMachine::sub_cmd_callback(bool sub_cmd_success)
{
  std::unique_lock<std::mutex>lck(*mtx_);
  *sub_cmd_success_ = sub_cmd_success;
  cv_->notify_one();
}

std::string AMRStateMachine::get_current_state() {
  return state_to_string(current_state_);
}

void AMRStateMachine::enter_idle_state()
{
  if (current_state_ == AMRStateMachine::ON_AE) {
    auto_mapper_client_->cancel_goal();
    return;
  }
  //Todo
  //check auto mapper 和 navigator client是否连接上
}

void AMRStateMachine::enter_ready_state()
{
  if (send_navigator_cmd_) {
    if (current_state_ == AMRStateMachine::FOLLOW_PATH_WAIT ||
        current_state_ == AMRStateMachine::ON_FOLLOW_PATH) {
          navigator_client_->cancel_goal(false);
    } else if (current_state_ == AMRStateMachine::ON_P2PNAV ||
               current_state_ == AMRStateMachine::P2PNAV_WAIT) {
          navigator_client_->cancel_goal(true);
      }
      send_navigator_cmd_ = false;
  } else if (send_mapper_cmd_) {
      auto_mapper_client_->cancel_goal();
      send_mapper_cmd_ = false;
  }
}

void AMRStateMachine::enter_me_done_state()
{
  send_mapper_cmd_ = true;
  reset_odometer();
  switch_rc_mode();
  destroy_cartographer_and_save_map();
  send_me_finish_message();
}

void AMRStateMachine::enter_on_me_state()
{
  send_mapper_cmd_ = true;
  reset_odometer();
  switch_navigation_mode();
  launch_cartographer_and_clear_map();
}

void AMRStateMachine::enter_on_ae_state()
{
  send_mapper_cmd_ = true;
  auto_mapper_client_->start_ae();
}

void AMRStateMachine::enter_on_p2p_state(const Message& msg)
{
  send_navigator_cmd_ = true;
  navigator_client_->start_p2p_nav(msg.param);
}

void AMRStateMachine::enter_on_follow_path_state(const Message& msg)
{
  send_navigator_cmd_ = true;
  path_buffer_ = msg.param;
  navigator_client_->start_follow_path(path_buffer_);
}

void AMRStateMachine::enter_on_error_state()
{
  if (current_state_ != AMRStateMachine::ON_LOW_POWER_ERROR) {
    if (send_navigator_cmd_) {
      if (current_state_ == AMRStateMachine::FOLLOW_PATH_WAIT ||
          current_state_ == AMRStateMachine::ON_FOLLOW_PATH) {
        navigator_client_->cancel_goal(false);
      } else if (current_state_ == AMRStateMachine::ON_P2PNAV ||
        current_state_ == AMRStateMachine::P2PNAV_WAIT) {
        navigator_client_->cancel_goal(true);
      }
      send_navigator_cmd_ = false;
    } else if (send_mapper_cmd_) {
      auto_mapper_client_->cancel_goal();
      send_mapper_cmd_ = false;
    }
  }
}

void AMRStateMachine::enter_follow_path_wait_state()
{
  navigator_client_->cancel_goal(false, true);//cancel goal 待讨论 下次resume时
}

void AMRStateMachine::enter_on_low_power_error_state()
{
  if (current_state_ == AMRStateMachine::ON_LOW_POWER) {
    navigator_client_->cancel_goal(true);
    return;
  }
}

void AMRStateMachine::enter_on_low_power_state()
{
  //cancel all goal
  if (send_navigator_cmd_) {
    if (current_state_ == AMRStateMachine::FOLLOW_PATH_WAIT ||
        current_state_ == AMRStateMachine::ON_FOLLOW_PATH) {
        navigator_client_->cancel_goal(false);
    } else if (current_state_ == AMRStateMachine::ON_P2PNAV ||
        current_state_ == AMRStateMachine::P2PNAV_WAIT) {
        navigator_client_->cancel_goal(true);
    }
    send_navigator_cmd_ = false;
  } else if (send_mapper_cmd_) {
    auto_mapper_client_->cancel_goal();
    send_mapper_cmd_ = false;
  }
  return_charging_station();
}

void AMRStateMachine::enter_p2p_wait_state()
{
  navigator_client_->cancel_goal(true, true);//cancel goal 待讨论 下次resume时
}

void* AMRStateMachine::get_current_path()
{
  return path_buffer_;
}

void AMRStateMachine::return_charging_station()
{
  navigator_client_->navigate_to_charging();
}

bool AMRStateMachine::check_potential_state(int cmd)
{
  RCLCPP_INFO(logger_, "Receive cmd: %s, current_state:%s",
             Command::cmd_to_string(cmd).c_str(), get_current_state().c_str());
  if (!has_potential_cmd_
       && (cmd == Command::AE || cmd == Command::ME)
       && (current_state_ == IDLE || current_state_ == READY)) {
    has_potential_cmd_ = true;
    return true;
  }
  if (!has_potential_cmd_
      && cmd == Command::P2PNAV
      && (current_state_ == READY ||
	      current_state_ == FOLLOW_PATH_WAIT ||
		  current_state_ == P2PNAV_WAIT)) {
    has_potential_cmd_ = true;
    return true;
  }
  if (!has_potential_cmd_
      && cmd == Command::FOLLOW_PATH
      && (current_state_ == READY ||
	      current_state_ == FOLLOW_PATH_WAIT ||
		  current_state_ == P2PNAV_WAIT)) {
    has_potential_cmd_ = true;
    return true;
  }
  return false;
}

void AMRStateMachine::set_nav_client(std::shared_ptr<NavigatorActionClient>& nav_client)
{
  navigator_client_ = nav_client;
}

void AMRStateMachine::set_auto_mapper_client(
      std::shared_ptr<AutoMapperActionClient>& auto_mapper_client)
{
  auto_mapper_client_ = auto_mapper_client;
}

void AMRStateMachine::set_status_transporter(
      std::shared_ptr<AMRStatusTransporter>& status_transporter)
{
  amr_status_transporter_ = status_transporter;
}

void AMRStateMachine::set_cartographer_client(
      std::shared_ptr<CartographerServiceClient>& car_client)
{
  cartographer_client_ = car_client;
}

void AMRStateMachine::set_amr_mode_client(
      std::shared_ptr<AMRModeServiceClient>& amr_mode_client)
{
  amr_mode_client_ = amr_mode_client;
}

void AMRStateMachine::destroy_cartographer_and_save_map()
{
  cartographer_client_->destroy_cartographer_and_save_map();
}

void AMRStateMachine::launch_cartographer_and_clear_map()
{
  cartographer_client_->launch_cartographer_and_clear_map();
}

void AMRStateMachine::reset_odometer()
{
  amr_mode_client_->reset_odometer();
}

void AMRStateMachine::switch_rc_mode()
{
  amr_mode_client_->change_mode(AMRControlMode::Remote_Controller);
}

void AMRStateMachine::switch_navigation_mode()
{
  amr_mode_client_->change_mode(AMRControlMode::Navigation);
}

void AMRStateMachine::send_me_finish_message()
{
  Message msg;
  msg.type = Message::ME_FINISH;
  queue_.push(msg);
}

}