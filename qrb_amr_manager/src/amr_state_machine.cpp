/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_state_machine.hpp"
#include "amr_manager.hpp"
#include "message_queue.hpp"

#include <mutex>
#include <condition_variable>
#include <iostream>

using namespace std;
namespace qrb
{
namespace amr_manager
{

AMRStateMachine::AMRStateMachine()
{

}

AMRStateMachine::~AMRStateMachine()
{

}

void AMRStateMachine::register_start_p2p_nav_callback(start_p2p_func_t cb)
{
  RCLCPP_INFO(logger_, "register_start_p2p_nav_callback");
}

void AMRStateMachine::register_start_follow_path_callback(start_follow_path_func_t cb)
{
  RCLCPP_INFO(logger_, "register_start_follow_path_callback");
}

void AMRStateMachine::register_sub_cmd_callback(sub_cmd_func_t cb)
{
  RCLCPP_INFO(logger_, "register_sub_cmd_callback");
}

void AMRStateMachine::register_start_charging_callback(start_charging_func_t cb)
{
  RCLCPP_INFO(logger_, "register_start_charging_callback");
}

void AMRStateMachine::register_notify_exception_callback(notify_exception_func_t cb)
{
  RCLCPP_INFO(logger_, "register_notify_exception_callback");
}

void AMRStateMachine::register_send_amr_state_changed_callback(send_amr_state_changed_func_t cb)
{
  RCLCPP_INFO(logger_, "register_send_amr_state_changed_callback");
}

void AMRStateMachine::register_navigate_to_charging_callback(navigate_to_charging_func_t cb)
{
  RCLCPP_INFO(logger_, "register_navigate_to_charging_callback");
}

void AMRStateMachine::init_amr()
{

}

void AMRStateMachine::release_amr()
{

}

void AMRStateMachine::me_completed()
{

}

void AMRStateMachine::process_cmd(int cmd, void* buffer, size_t len)
{

}

void AMRStateMachine::process_sub_cmd(int cmd)
{

}

void AMRStateMachine::process_event(int event, int error_code)
{

}

void AMRStateMachine::handle_msg()
{

}

bool AMRStateMachine::update_state(const Message& msg)
{
  RCLCPP_INFO(logger_,"update state: %s", Message::msg_to_string(msg.type).c_str());

  RCLCPP_INFO(logger_,"current state: %s, last state: %s",
           get_current_state().c_str(), state_to_string(last_state).c_str());
  return true;
}

void AMRStateMachine::notify_state_machine_changed()
{
  RCLCPP_INFO(logger_,"send_amr_state_changed:%s", get_current_state().c_str());
}

void AMRStateMachine::handle_failed(const Message& msg)
{

}

void AMRStateMachine::sub_cmd_callback(bool sub_cmd_success)
{

}

std::string AMRStateMachine::get_current_state() {
  return state_to_string(current_state_);
}

void AMRStateMachine::enter_idle_state()
{

}

void AMRStateMachine::enter_ready_state()
{

}

void AMRStateMachine::enter_me_done_state()
{

}

void AMRStateMachine::enter_on_me_state()
{

}

void AMRStateMachine::enter_on_ae_state()
{

}

void AMRStateMachine::enter_on_p2p_state(const Message& msg)
{

}

void AMRStateMachine::enter_on_follow_path_state(const Message& msg)
{

}

void AMRStateMachine::enter_on_error_state()
{

}

void AMRStateMachine::enter_follow_path_wait_state()
{
}

void AMRStateMachine::enter_on_return_charging_state()
{

}

void AMRStateMachine::enter_p2p_wait_state()
{

}

void AMRStateMachine::enter_low_power_charging_state()
{
  //TODO:
}

void* AMRStateMachine::get_current_path()
{
  return path_buffer_;
}

void AMRStateMachine::return_charging_station()
{
}

bool AMRStateMachine::check_potential_state(int cmd)
{
  RCLCPP_INFO(logger_, "Receive cmd: %s, current_state:%s",
             Command::cmd_to_string(cmd).c_str(), get_current_state().c_str());

  return false;
}


void AMRStateMachine::destroy_cartographer_and_save_map()
{
  //TODO:
}

void AMRStateMachine::launch_cartographer_and_clear_map()
{
  //TODO:
}

void AMRStateMachine::reset_odometer()
{
  //TODO:
}

void AMRStateMachine::send_me_finish_message()
{

}
}  // namespace amr_manager
}  // namespace qrb