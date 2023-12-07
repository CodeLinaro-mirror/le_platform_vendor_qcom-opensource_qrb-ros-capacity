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

}

AMRStateMachine::~AMRStateMachine()
{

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
  return true;
}

void AMRStateMachine::notify_state_machine_changed()
{
}

void AMRStateMachine::handle_failed(const Message& msg)
{
}

void AMRStateMachine::sub_cmd_callback(bool sub_cmd_success)
{
}

std::string AMRStateMachine::get_current_state()
{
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

void AMRStateMachine::enter_on_low_power_error_state()
{
}

void AMRStateMachine::enter_on_low_power_state()
{
}

void AMRStateMachine::enter_p2p_wait_state()
{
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
  return false;
}

void AMRStateMachine::set_nav_client(std::shared_ptr<NavigatorActionClient>& nav_client)
{
}

void AMRStateMachine::set_auto_mapper_client(
      std::shared_ptr<AutoMapperActionClient>& auto_mapper_client)
{
}

void AMRStateMachine::set_status_transporter(
      std::shared_ptr<AMRStatusTransporter>& status_transporter)
{
}

void AMRStateMachine::set_cartographer_client(
      std::shared_ptr<CartographerServiceClient>& car_client)
{
}

void AMRStateMachine::set_amr_mode_client(
      std::shared_ptr<AMRModeServiceClient>& amr_mode_client)
{
}

void AMRStateMachine::destroy_cartographer_and_save_map()
{
}

void AMRStateMachine::launch_cartographer_and_clear_map()
{
}

void AMRStateMachine::reset_odometer()
{
}

void AMRStateMachine::switch_rc_mode()
{
}

void AMRStateMachine::switch_navigation_mode()
{
}

void AMRStateMachine::send_me_finish_message()
{
}
}