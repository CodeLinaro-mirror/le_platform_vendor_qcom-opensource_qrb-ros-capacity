
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <filesystem>
#include "arm_record_playback/arm_record_executor.hpp"
#include "utils/timer.hpp"
#include "qrb_robot_arm_manager/utils/common.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
constexpr std::chrono::milliseconds default_record_wait_ms(30);

class ArmRecordTimerHandler
{
public:
  static void timer_handler(int signo)
  {
    if (signo == SIGUSR1 && ArmRecordTimerHandler::callback) {
      ArmRecordTimerHandler::callback();
    }
  }
  static std::function<void()> callback;
};
std::function<void()> ArmRecordTimerHandler::callback = nullptr;

inline void ArmRecordExecutor::publish_feedback_(
    ArmRecordPlaybackFeedback& feedback,
    std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  auto end = std::chrono::high_resolution_clock::now();
  feedback.elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  this->action_response_callback_->publish_feedback(feedback);
}

inline void ArmRecordExecutor::stop_action_()
{
  memset(&this->uuid_, 0, sizeof(this->uuid_));
  this->action_response_callback_ = nullptr;
  this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_ACTION_END, nullptr);
}

inline void ArmRecordExecutor::handle_error_()
{
  this->action_response_callback_->publish_result(false);
  this->stop_action_();
}

void ArmRecordExecutor::timer_handler_()
{
  {
    std::lock_guard<std::mutex> lock(this->cv_mutex_);
  }
  this->cv_.notify_one();
}

void ArmRecordExecutor::start_arm_record(std::shared_ptr<StartArmRecordArg> arg)
{
  this->uuid_ = arg->uuid;
  this->action_response_callback_ = arg->action_response_callback;
  this->stop_ = false;

  if (arg->record_id <= 0 || arg->sample_rate <= 0 || arg->sample_rate > MAX_RECORD_SAMPLE_RATE) {
    LOG(ERROR) << "invalid record id or sample rate.";
    this->handle_error_();
    return;
  }

  std::vector<uint8_t> valid_ids;
  if (!this->file_manager_->check_id_file(arg->record_id, valid_ids) || !valid_ids.empty()) {
    LOG(ERROR) << "check record id file failed or the id file has been saved.";
    this->handle_error_();
    return;
  }

  ManipulatorSetControlMode set_control_mode;
  if (arg->command == (uint8_t)ArmRecordCommand::CMD_CONTROLLING_RECORD) {
    set_control_mode = { DEFAULT_MANIPULATOR_ID, (int32_t)ManipulatorControlMode::CONTROLLING,
                         false };
  } else if (arg->command == (uint8_t)ArmRecordCommand::CMD_TEACHING_RECORD) {
    set_control_mode = { DEFAULT_MANIPULATOR_ID, (int32_t)ManipulatorControlMode::TEACHING, false };
  } else {
    LOG(ERROR) << "invalid command of starting arm record.";
    this->handle_error_();
    return;
  }

  if (!this->manipulator_control_manager_instance_.set_control_mode(set_control_mode) ||
      !set_control_mode.result) {
    LOG(ERROR) << "set control mode to controlling failed.";
    this->handle_error_();
    return;
  }

  auto file_path = this->file_manager_->get_file_path(this->arm_pose_file_suffix_, arg->record_id);
  if (std::filesystem::exists(file_path)) {
    std::filesystem::remove(file_path);
  }
  cv::FileStorage file(file_path, cv::FileStorage::WRITE);
  if (!file.isOpened()) {
    LOG(ERROR) << "open record file failed.";
    this->handle_error_();
    return;
  }
  file << "sample_rate" << std::to_string(arg->sample_rate);

  uint32_t period_ns = SECOND_TO_NANO_CNT / arg->sample_rate;

  std::unique_lock<std::mutex> lock(this->cv_mutex_);
  ArmRecordTimerHandler::callback = std::bind(&ArmRecordExecutor::timer_handler_, this);
  Timer timer;
  if (!timer.start_timer(1, period_ns, ArmRecordTimerHandler::timer_handler)) {
    LOG(ERROR) << "start timer failed.";
    file.release();
    this->handle_error_();
    return;
  }

  uint32_t pose_size = 0;
  bool result = true;
  ArmRecordPlaybackFeedback feedback;
  ManipulatorGetJointPose get_joint_pose;
  get_joint_pose.manipulator_id = DEFAULT_MANIPULATOR_ID;
  auto start_time = std::chrono::high_resolution_clock::now();
  while (!this->stop_) {
    this->cv_.wait(lock);
    if (!this->manipulator_control_manager_instance_.get_joint_pose(get_joint_pose,
                                                                    default_record_wait_ms) ||
        !get_joint_pose.result) {
      LOG(ERROR) << "get joint pose timeout or failed.";
      result = false;
      break;
    }
    file << this->arm_pose_name_prefix_ + std::to_string(pose_size++) << "[";
    for (const auto& pose : get_joint_pose.joints_pose) {
      file << pose;
    }
    file << "]";
    this->publish_feedback_(feedback, start_time);
  }

  timer.stop_timer();
  file << "pose_size" << std::to_string(pose_size);
  file.release();
  if (result) {
    if (!this->file_manager_->save_id_file(arg->record_id)) {
      LOG(ERROR) << "save record file failed.";
      result = false;
    }
  }
  this->action_response_callback_->publish_result(result);
  this->stop_action_();

  return;
}

void ArmRecordExecutor::stop_arm_record()
{
  this->stop_ = true;
}

ActionUuid ArmRecordExecutor::get_action_uuid()
{
  return this->uuid_;
}

}  // namespace arm_manager
}  // namespace qrb