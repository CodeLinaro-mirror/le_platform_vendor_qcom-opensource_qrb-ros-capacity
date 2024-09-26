// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__STATE_MACHINE_MANAGER_HPP_
#define QRB_ARM_MANAGER__STATE_MACHINE_MANAGER_HPP_

#include <thread>
#include <functional>
#include <mutex>
#include <memory>

#include "qrb_arm_manager/base/common.hpp"

namespace qrb
{
namespace arm_manager
{

enum class ArmServiceStateMachineEvent
{
  SERVICE_ARM_MANUAL_CONTROL,
  SERVICE_FILE_CHECK,
  SERVICE_FILE_CHANGE,
  ACTION_OPEN_CONTROL_START,
  ACTION_CLOSED_CONTROL_START,
  ACTION_STOP,
  YIELD_START,
  YIELD_STOP,
  ERROR_IN,
  ERROR_EXIT
};

struct ServiceCallback
{
  std::function<bool()> callback;
};
struct ActionCallback
{
  ActionUuid action_uuid;
  std::function<void(bool&, bool&)> callback;
};

class StateMachineManager
{
public:
  enum class ArmServiceStateMachine
  {
    READY,
    ON_OPEN_CONTROL_ACTION,
    ON_CLOSED_CONTROL_ACTION,
    YIELD,
    ERROR
  };

private:
  StateMachineManager() {}
  StateMachineManager(const StateMachineManager&) = delete;
  StateMachineManager& operator=(const StateMachineManager&) = delete;

  struct ActionThreadManager
  {
    ActionUuid action_uuid;
    bool thread_stop;
    bool thread_done;
    ActionThreadManager(ActionUuid action_uuid, bool thread_stop, bool thread_done)
      : action_uuid(action_uuid), thread_stop(thread_stop), thread_done(thread_done)
    {
    }
  };

  std::shared_ptr<ActionThreadManager> action_thread_manager_{ nullptr };

  std::mutex state_machine_lock_;
  ArmServiceStateMachine arm_service_state_{ ArmServiceStateMachine::READY };

  bool inline action_uuid_equal_(const ActionUuid& uuid1, const ActionUuid& uuid2);
  bool inline do_service_callback_(const ServiceCallback& service_callback);
  bool inline start_action_(const ActionCallback& action_callback);
  bool inline stop_action_();

public:
  bool handle_state_machine_service_event(ArmServiceStateMachineEvent event,
                                          const ServiceCallback& service_callback);
  bool handle_state_machine_action_event(ArmServiceStateMachineEvent event,
                                         const ActionCallback& action_callback);
  bool handle_state_machine_exception_event(ArmServiceStateMachineEvent event);

  static StateMachineManager& get_instance();
};

}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__STATE_MACHINE_MANAGER_HPP_