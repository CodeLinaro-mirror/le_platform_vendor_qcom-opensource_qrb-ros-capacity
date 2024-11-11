// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__STATE_MACHINE_MANAGER_HPP_
#define QRB_ARM_MANAGER__STATE_MACHINE_MANAGER_HPP_

#include <thread>
#include <functional>
#include <mutex>
#include <memory>
#include <any>
#include <unordered_map>

#include "utils/common.hpp"

namespace qrb
{
namespace arm_manager
{

enum class ArmManagerSmEvt
{
  EV_SET_CTL_MODE,
  EV_MOVE_TCP_POSE,
  EV_MOVE_JOINT_POSE,
  EV_CONTROL_CLAW,
  EV_START_ARM_CTL_RECORD,
  EV_START_ARM_TEACH_RECORD,
  EV_START_ARM_PLAYBACK,
  EV_SAVE_POSE_FILE,
  EV_START_POSE_COMPENSATION,
  EV_ACTION_END,
  EV_YIELD_START,
  EV_YIELD_STOP,
  EV_ERROR_IN
};

struct ArmManualCtlEvtHandler
{
  std::function<bool(std::any)> set_control_mode;
  std::function<bool(std::any)> move_tcp_pose;
  std::function<bool(std::any)> move_joint_pose;
  std::function<bool(std::any)> control_claw;
};

struct ArmRecordPlaybackEvtHandler
{
  std::function<bool(std::any)> start_arm_record;
  std::function<bool(std::any)> start_arm_playback;
  std::function<void()> stop_record_playback;
};

struct PoseCompensationEvtHandler
{
  std::function<bool(std::any)> save_pose_file;
  std::function<bool(std::any)> start_pose_compensation;
  std::function<void()> stop_pose_compensation;
};

struct ServiceCallback
{
  std::function<bool()> callback;
};
struct ActionCallback
{
  ActionUuid action_uuid;
  std::function<void()> start_action;
  std::function<void()> stop_action;
};

class StateMachineManager
{
public:
  enum class ArmManagerSmState
  {
    ST_READY,
    ST_OPEN_CTL_ACTION,
    ST_CLOSED_CTL_ACTION,
    ST_YIELD,
    ST_ERROR
  };
  struct SmTransition
  {
    ArmManagerSmState next_state;
    std::function<bool(std::any)>* action;
  };
  void register_arm_manual_control_evt_handler(const ArmManualCtlEvtHandler& handler);
  void register_arm_record_playback_evt_handler(const ArmRecordPlaybackEvtHandler& handler);
  void register_pose_compensation_evt_handler(const PoseCompensationEvtHandler& handler);
  bool handle_event(ArmManagerSmEvt event, std::any data);

  static StateMachineManager& get_instance();

private:
  StateMachineManager();
  StateMachineManager(const StateMachineManager&) = delete;
  StateMachineManager& operator=(const StateMachineManager&) = delete;

  struct PairHash
  {
    template <class T1, class T2>
    std::size_t operator()(const std::pair<T1, T2>& p) const
    {
      auto first = std::hash<T1>{}(p.first);
      auto second = std::hash<T2>{}(p.second);
      return first ^ second;
    }
  };
  std::unordered_map<std::pair<ArmManagerSmState, ArmManagerSmEvt>, SmTransition, PairHash>
      sm_trans_table_;

  struct ActionThreadManager
  {
    ActionUuid action_uuid;
    std::function<void()> stop_action;
  };
  std::shared_ptr<ActionThreadManager> action_thread_manager_{ nullptr };
  std::function<bool(std::any)> stop_action_handler_;

  ArmManualCtlEvtHandler arm_manual_ctl_evt_handler_;
  ArmRecordPlaybackEvtHandler arm_record_playback_evt_handler_;
  PoseCompensationEvtHandler pose_compensation_evt_handler_;

  std::mutex state_machine_lock_;
  ArmManagerSmState arm_manager_state_{ ArmManagerSmState::ST_READY };

  bool stop_all_action_(std::any);
};

}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__STATE_MACHINE_MANAGER_HPP_