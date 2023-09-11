/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_NAV_ACTION_CLIENT
#define AMR_CONTROLLER_NAV_ACTION_CLIENT


#include "amr_state_machine.h"
#include <memory>




namespace amr_controller
{
class AMRStateMachine;

class NavigatorActionClient
{
private:

  std::shared_ptr<AMRStateMachine> state_machine_;

  bool is_pausing_ = false;
  bool is_return_charging_ = false;

  void create_client();
  void p2p_send_goal(void* buffer = NULL);
  void follow_send_goal(void* path);

public:
  NavigatorActionClient(std::shared_ptr<AMRStateMachine> & state_machine);
  ~NavigatorActionClient();
  void start_p2p_nav(void* buffer);
  void start_follow_path(void* path);
  void cancel_goal(bool is_p2p, bool is_pause = false);
  void resume_goal(bool is_p2p);
  void navigate_to_charging();

};

}

#endif