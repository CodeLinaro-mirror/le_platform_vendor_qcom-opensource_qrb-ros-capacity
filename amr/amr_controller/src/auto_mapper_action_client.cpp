/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_state_machine.h"
#include "auto_mapper_action_client.h"
#include "cmd_action_server.h"

namespace amr_controller
{

AutoMapperActionClient::AutoMapperActionClient()
{
}

AutoMapperActionClient::~AutoMapperActionClient()
{
}

void AutoMapperActionClient::start_ae()
{
}

void AutoMapperActionClient::cancel_goal()
{
}

void AutoMapperActionClient::create_client()
{
}

void AutoMapperActionClient::send_goal()
{
}

void AutoMapperActionClient::goal_response_callback(std::shared_future<GoalHandleAE::SharedPtr> future)
{
}

void AutoMapperActionClient::feedback_callback()
{
}

void AutoMapperActionClient::result_callback()
{
}
}