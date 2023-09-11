/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_CMD_ACTION_SERVER
#define AMR_CONTROLLER_CMD_ACTION_SERVER

#include "amr_interfaces/action/cmd.hpp"
#include "amr_state_machine.h"
#include <memory>
#include <string>


using Cmd = amr_interfaces::action::Cmd;

namespace amr_controller
{

class AMRStateMachine;

class Command
{
public:
  const static int ME = 1;
  const static int AE = 2;
  const static int P2PNAV = 3;
  const static int FOLLOW_PATH = 4;

  static std::string cmd_to_string(int cmd)
  {
    std::string message;
    switch (cmd) {
      case ME:
        message = "ME";
        break;
      case AE:
        message = "AE";
        break;
      case P2PNAV:
        message = "P2PNAV";
        break;
      case FOLLOW_PATH:
        message = "FOLLOW_PATH";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

};

class CmdActionServer
{
private:

  std::shared_ptr<AMRStateMachine> state_machine_;
  bool is_waiting_command_;
  void create_server();

  void handle_accepted();
  void execute();
  void set_waiting_command_flag(bool flag);

public:
  explicit CmdActionServer();
  ~CmdActionServer();
  bool is_waiting_command_feedback();
  static void command_status_completed(bool cmd_status);
  static void motion_pose_changed();

};

}

#endif