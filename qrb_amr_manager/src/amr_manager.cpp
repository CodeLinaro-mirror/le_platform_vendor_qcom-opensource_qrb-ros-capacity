/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <utility>

#include "amr_manager.hpp"

namespace qrb
{
namespace amr_manager
{

AMRManager::AMRManager()
{
  printf("AMRManager:\n");
  init();
}

AMRManager::~AMRManager()
{
}

void AMRManager::register_start_p2p_nav_callback(start_p2p_func_t cb)
{

}

void AMRManager::register_start_follow_path_callback(start_follow_path_func_t cb)
{
}

void AMRManager::register_change_mode_callback(change_mode_func_t cb)
{
}

void AMRManager::register_sub_cmd_callback(sub_cmd_func_t cb)
{
}

void AMRManager::register_start_charging_callback(start_charging_func_t cb)
{
}

void AMRManager::register_notify_exception_callback(notify_exception_func_t cb)
{
}

void AMRManager::register_send_amr_state_changed_callback(send_amr_state_changed_func_t cb)
{
}

void AMRManager::register_navigate_to_charging_callback(navigate_to_charging_func_t cb)
{
}

void AMRManager::process_event(int event)
{

}

void AMRManager::process_event(int event, int error_code)
{

}

bool AMRManager::check_potential_state(int cmd)
{

}

void AMRManager::process_cmd(int cmd, void* buffer, size_t len)
{

}

void AMRManager::init_amr()
{

}

void AMRManager::release_amr()
{

}

void AMRManager::me_completed()
{

}

void AMRManager::set_developer_mode(bool val)
{

}

void AMRManager::process_sub_cmd(int cmd)
{

}

void AMRManager::notify_amr_state_changed(int state)
{

}

void AMRManager::notify_battery_changed(float battery_vol)
{

}

void AMRManager::notify_charging_state_changed(uint8_t state)
{

}

void AMRManager::init()
{
  RCLCPP_INFO(logger_, "init");
}
}  // namespace navigation_manager
}  // namsapce qrb
