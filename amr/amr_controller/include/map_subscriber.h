/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_MAP_SUB
#define AMR_CONTROLLER_MAP_SUB


#include "amr_status_transporter.h"
#include "amr_state_machine.h"
#include <memory>


namespace amr_controller
{

class MapSubscriber
{
private:
  std::shared_ptr<AMRStatusTransporter> amr_status_transporter_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  void init_subscription();
  bool read_map();
  void save_map();
  int receive_map_count_ = 0;

public:
  MapSubscriber(
    std::shared_ptr<AMRStateMachine> & state_machine,
    std::shared_ptr<AMRStatusTransporter> & amr_status_transporter);
  ~MapSubscriber();
  void subscriber_callback();
};
}
#endif