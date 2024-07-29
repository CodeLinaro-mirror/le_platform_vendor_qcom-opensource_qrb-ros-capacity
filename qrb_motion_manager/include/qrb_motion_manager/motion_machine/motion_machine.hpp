// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__MOTION_MACHINE_HPP_
#define QRB_MOTION_MANAGER__MOTION_MACHINE_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/motion_machine/message.hpp"
#include "qrb_motion_manager/motion_machine/message_queue.hpp"
#include "qrb_motion_manager/motion_planner/planner_controller.hpp"

namespace qrb
{
namespace motion_manager
{

enum class MACHINE_STATE : int
{
  IDLE = 0,
  ON_MOTION = 1,
  ABNORMAL = 2,
};

typedef std::function<void(MACHINE_STATE old_state, MACHINE_STATE current_state)>
  state_change_callback_func_t;

class MotionMachine
{
public:
  MotionMachine(std::shared_ptr<PlannerController> planner);

  ~MotionMachine();

  void process_motion_start_command(std::shared_ptr<MotionInfo> motion_info,
                                    int request_id,
                                    machine_command_callback_func_t callback);

  void process_motion_stop_command(int request_id);

  void process_motion_end_command();

  void process_abnormal_command();

  void process_normal_command();

  void register_state_change_callback(state_change_callback_func_t cb);

private:
  void init_machine();

  void handle_message();

  bool update_machine_state(Message message);

  void handle_message_failed(Message message);

  void notify_state_change(MACHINE_STATE old_state, MACHINE_STATE current_state);

  bool enter_on_motion_state(Message message);

  bool enter_idle_state();

  bool enter_abnormal_state();


  MACHINE_STATE current_state_;
  MACHINE_STATE old_state_;
  std::vector<state_change_callback_func_t> state_change_cb_;
  MessageQueue queue_;
  Message current_motion_message_;
  std::shared_ptr<std::thread> machine_thread_;
  bool working_ = true;
  std::shared_ptr<PlannerController> planner_;
};

}  // namespace motion_manager
}  // namespace qrb


#endif  // QRB_MOTION_MANAGER__MOTION_MACHINE_HPP_