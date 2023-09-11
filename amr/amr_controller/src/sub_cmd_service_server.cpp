/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_interfaces/srv/sub_cmd.hpp"
#include "sub_cmd_service_server.h"
#include "amr_state_machine.h"
#include <mutex>
#include <condition_variable>

//sendSubCmd这个API可以有返回值，这样statusCommand的回调只有cmd能回调到
namespace amr_controller
{

SubCmdServer::SubCmdServer(std::mutex & mtx, std::condition_variable & cv, bool & success,
    std::shared_ptr<AMRStateMachine> & state_machine)
: mtx_(&mtx),
  cv_(&cv),
  success_(&success),
  state_machine_(state_machine)
{
}

SubCmdServer::~SubCmdServer()
{
}

void SubCmdServer::init_service()
{
}

void SubCmdServer::handle_sub_cmd()
{
}

}