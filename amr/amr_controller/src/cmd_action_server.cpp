/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_interfaces/action/cmd.hpp"
#include "cmd_action_server.h"
#include <iostream>
#include <memory>


using Cmd = amr_interfaces::action::Cmd;


namespace amr_controller
{

CmdActionServer::CmdActionServer()

{
}

CmdActionServer::~CmdActionServer()
{

}

void CmdActionServer::motion_pose_changed()
{

}

void CmdActionServer::command_status_completed(bool cmdStatus)
{

}

bool CmdActionServer::is_waiting_command_feedback()
{
  return is_waiting_command_;
}


void CmdActionServer::create_server()
{
}

void CmdActionServer::set_waiting_command_flag(bool flag)
{
  is_waiting_command_ = flag;
}

void CmdActionServer::handle_accepted()
{
}

void CmdActionServer::execute()
{
}

}