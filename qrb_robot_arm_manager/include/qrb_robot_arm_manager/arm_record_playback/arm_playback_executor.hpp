// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_PLAYBACK_EXECUTOR_HPP_
#define QRB_ARM_MANAGER__ARM_PLAYBACK_EXECUTOR_HPP_

#include <condition_variable>
#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "arm_record_playback/arm_record_playback_interface.hpp"
#include "utils/file_manager.hpp"
#include "utils/timer.hpp"
#include "opencv2/opencv.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmPlaybackExecutor
{
public:
  ArmPlaybackExecutor(std::shared_ptr<FileManager> file_manager,
                      const std::string& arm_pose_file_suffix,
                      const std::string& arm_pose_name_prefix)
    : file_manager_(file_manager)
    , arm_pose_file_suffix_(arm_pose_file_suffix)
    , arm_pose_name_prefix_(arm_pose_name_prefix)
  {
  }
  void start_arm_playback(std::shared_ptr<StartArmPlaybackArg> arg);
  void stop_arm_playback();
  ActionUuid get_action_uuid();

private:
  StateMachineManager& state_machine_instance_{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };

  ActionUuid uuid_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  const std::string arm_pose_file_suffix_;
  const std::string arm_pose_name_prefix_;
  std::shared_ptr<ArmRecordPlaybackActionCallback> action_response_callback_{ nullptr };

  std::condition_variable cv_;
  std::mutex cv_mutex_;
  bool stop_{ false };

  inline void publish_feedback_(ArmRecordPlaybackFeedback& feedback,
                                std::chrono::time_point<std::chrono::high_resolution_clock> start);
  inline void stop_action_();
  inline void handle_error_();
  void timer_handler_();
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_PLAYBACK_EXECUTOR_HPP_