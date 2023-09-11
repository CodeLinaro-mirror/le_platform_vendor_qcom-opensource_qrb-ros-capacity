/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_SUB_CMD_SERVER
#define AMR_CONTROLLER_SUB_CMD_SERVER

#include "amr_interfaces/srv/sub_cmd.hpp"
#include "amr_state_machine.h"
#include <mutex>
#include <condition_variable>
#include <memory>
#include <string>

namespace amr_controller
{

class SubCommand
{
public:
  const static int CANCEL = 1;
  const static int PAUSE = 2;
  const static int RESUME = 3;

  static std::string subcmd_to_string(int cmd)
  {
    std::string message;
    return message;
  }

};

class SubCmdServer
{
private:
  std::mutex *mtx_;
  std::condition_variable *cv_;
  bool *success_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  void init_service();
  void handle_sub_cmd();

public:
  SubCmdServer(std::mutex & mtx, std::condition_variable & cv, bool & success,
    std::shared_ptr<AMRStateMachine> & state_machine);
  ~SubCmdServer();

};

}

#endif