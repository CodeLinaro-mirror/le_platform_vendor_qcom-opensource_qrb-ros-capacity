/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_state_machine.h"
#include "navigator_action_client.h"
#include "cmd_action_server.h"

namespace amr_controller
{

NavigatorActionClient::NavigatorActionClient(std::shared_ptr<AMRStateMachine> & state_machine)
: state_machine_(state_machine)
{
  create_client();
}

NavigatorActionClient::~NavigatorActionClient()
{
}

void NavigatorActionClient::create_client()
{
}

void NavigatorActionClient::start_p2p_nav(void* buffer)
{
}

void NavigatorActionClient::start_follow_path(void* path)
{
}

void NavigatorActionClient::follow_send_goal(void* path = NULL)
{
}

void NavigatorActionClient::p2p_send_goal(void* buffer)
{
}

void NavigatorActionClient::cancel_goal(bool is_p2p, bool is_pause)
{
}

void NavigatorActionClient::navigate_to_charging()
{
}

void NavigatorActionClient::resume_goal(bool is_p2p)
{
}

}
