// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_PLAYBACK_EXECUTOR_HPP_
#define QRB_ARM_MANAGER__ARM_PLAYBACK_EXECUTOR_HPP_

#include <condition_variable>
#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "arm_record_playback/arm_record_playback_data_type.hpp"
#include "base/file_manager.hpp"
#include "base/timer.hpp"
#include "opencv2/opencv.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmPlaybackExecutor
{
public:
  ArmPlaybackExecutor(uint8_t id, const ActionUuid& uuid, std::shared_ptr<FileManager> file_manager,
                      const std::string& arm_pose_file_suffix,
                      const std::string& arm_pose_name_prefix,
                      std::shared_ptr<ArmRecordPlaybackActionCallback> callback)
    : record_id_(id)
    , uuid_(uuid)
    , file_manager_(file_manager)
    , arm_pose_file_suffix_(arm_pose_file_suffix)
    , arm_pose_name_prefix_(arm_pose_name_prefix)
    , action_response_callback_(callback)
  {
  }
  void start_arm_playback(bool& stop, bool& done);

private:
  StateMachineManager& state_machine_instance{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };

  uint8_t record_id_;
  ActionUuid uuid_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  const std::string arm_pose_file_suffix_;
  const std::string arm_pose_name_prefix_;
  std::shared_ptr<ArmRecordPlaybackActionCallback> action_response_callback_{ nullptr };

  ArmRecordPlaybackFeedback feedback_;
  std::condition_variable cv_;
  std::mutex cv_mutex_;
  std::shared_ptr<ManipulatorMoveJointPose> move_joint_pose_{ nullptr };
  uint32_t pose_size_{ 0 };
  uint32_t pose_cnt_{ 0 };
  uint32_t sample_rate_{ 0 };
  bool* stop_ptr_{ nullptr };
  bool result_{ false };
  cv::FileStorage file_;
  Timer timer_;
  std::chrono::time_point<std::chrono::high_resolution_clock> start_time_;

  inline void publish_feedback_(std::chrono::time_point<std::chrono::high_resolution_clock> start);
  inline void stop_action_(bool& done);
  inline void handle_result_(bool& done, bool result);
  inline void handle_error_(bool& done);
  inline void notify_thread_();
  void timer_handler_();
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_PLAYBACK_EXECUTOR_HPP_