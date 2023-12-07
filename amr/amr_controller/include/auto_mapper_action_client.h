/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AUTO_MAPPER_ACTION_CLIENT
#define AMR_CONTROLLER_AUTO_MAPPER_ACTION_CLIENT


#include "amr_interfaces/action/ae.hpp"
#include "amr_state_machine.h"
#include <memory>

using AE = amr_interfaces::action::AE;

namespace amr_controller
{
class AMRStateMachine;

class AutoMapperActionClient
{
private:
  std::shared_ptr<AMRStateMachine> state_machine_;

  void create_client();
  void send_goal();
  void goal_response_callback();
  void feedback_callback();
  void result_callback();

public:
  AutoMapperActionClient(;
  ~AutoMapperActionClient();
  void start_ae();
  void cancel_goal();

};

}

#endif