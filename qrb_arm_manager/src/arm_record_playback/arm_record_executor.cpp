
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_record_playback/arm_record_executor.hpp"
#include "base/timer.hpp"
#include "qrb_arm_manager/base/common.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
class ArmRecordTimerHandler
{
public:
  static void timer_handler_(int signo)
  {
    if (signo == SIGUSR1 && ArmRecordTimerHandler::callback) {
      ArmRecordTimerHandler::callback();
    }
  }
  static std::function<void()> callback;
};
std::function<void()> ArmRecordTimerHandler::callback = nullptr;

inline void ArmRecordExecutor::publish_feedback_(
    std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  auto end = std::chrono::high_resolution_clock::now();
  this->feedback_.elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  this->action_response_callback_->publish_feedback(this->feedback_);
}

inline void ArmRecordExecutor::stop_action_(bool& done)
{
  done = true;
  this->state_machine_instance.handle_state_machine_action_event(
      qrb::arm_manager::ArmServiceStateMachineEvent::ACTION_STOP,
      ActionCallback{ this->uuid_, nullptr });
}

inline void ArmRecordExecutor::handle_result_(bool& done, bool result)
{
  this->file_ << "pose_size" << std::to_string(this->pose_size_);
  this->file_.release();
  if (result) {
    if (!this->file_manager_->save_id_file(this->record_id_)) {
      LOG(ERROR) << "save record file failed.";
      result = false;
    }
  }
  this->action_response_callback_->publish_result(result);
  this->stop_action_(done);
}

inline void ArmRecordExecutor::handle_error_(bool& done)
{
  this->action_response_callback_->publish_result(false);
  this->stop_action_(done);
}

inline void ArmRecordExecutor::notify_thread_()
{
  this->timer_.stop_timer();
  {
    std::lock_guard<std::mutex> lock(this->cv_mutex_);
  }
  this->cv_.notify_one();
}

void ArmRecordExecutor::timer_handler_()
{
  if (!(*(this->stop_ptr_))) {
    if (!this->manipulator_control_manager_instance_.get_joint_pose(this->get_joint_pose_) ||
        !this->get_joint_pose_.result) {
      LOG(ERROR) << "get joint pose failed.";
      this->result_ = false;
      this->notify_thread_();
      return;
    }
    this->file_ << this->arm_pose_name_prefix_ + std::to_string(this->pose_size_++) << "[";
    for (const auto& pose : this->get_joint_pose_.joints_pose) {
      this->file_ << pose;
      // LOG(INFO) << "joint pose: " << pose;
    }
    this->file_ << "]";
    this->publish_feedback_(this->start_time_);
  } else {
    this->result_ = true;
    this->notify_thread_();
  }

  return;
}

void ArmRecordExecutor::start_arm_record(bool& stop, bool& done)
{
  ManipulatorSetControlMode set_control_mode;
  if (this->commond_ == RECORD_CMD_CONTROLLING) {
    set_control_mode = { DEFAULT_MANIPULATOR_ID, (int32_t)ManipulatorControlMode::CONTROLLING,
                         false };
  } else if (this->commond_ == RECORD_CMD_TEACHING) {
    set_control_mode = { DEFAULT_MANIPULATOR_ID, (int32_t)ManipulatorControlMode::TEACHING, false };
  } else {
    LOG(ERROR) << "invalid commond of starting arm record.";
    this->handle_error_(done);
    return;
  }
  if (!this->manipulator_control_manager_instance_.set_control_mode(set_control_mode) ||
      !set_control_mode.result) {
    LOG(ERROR) << "set control mode to controlling failed.";
    this->handle_error_(done);
    return;
  }

  if (this->sample_rate_ <= 0 || this->sample_rate_ > MAX_RECORD_SAMPLE_RATE) {
    LOG(ERROR) << "invalid sample rate.";
    this->handle_error_(done);
    return;
  }

  std::vector<uint8_t> valid_ids;
  bool result = this->file_manager_->check_id_file(this->record_id_, valid_ids);
  if (!result || !valid_ids.empty()) {
    LOG(ERROR) << "check record id file failed or the id file has been saved.";
    this->handle_error_(done);
    return;
  }

  if (!this->file_manager_) {
    LOG(ERROR) << "pointer of file manager is nullptr.";
    this->handle_error_(done);
    return;
  }
  auto file_path =
      this->file_manager_->get_file_path(this->arm_pose_file_suffix_, this->record_id_);
  cv::FileStorage file(file_path, cv::FileStorage::WRITE);
  if (!file.isOpened()) {
    LOG(ERROR) << "open record file failed.";
    this->handle_error_(done);
    return;
  }
  this->file_ = file;
  this->file_ << "sample_rate" << std::to_string(this->sample_rate_);

  this->stop_ptr_ = &stop;
  this->get_joint_pose_.manipulator_id = DEFAULT_MANIPULATOR_ID;

  uint32_t period_ns = SECOND_TO_NANO_CNT / this->sample_rate_;

  std::unique_lock<std::mutex> lock(this->cv_mutex_);
  ArmRecordTimerHandler::callback = std::bind(&ArmRecordExecutor::timer_handler_, this);
  this->start_time_ = std::chrono::high_resolution_clock::now();
  Timer timer;
  if (!timer.start_timer(1, period_ns, ArmRecordTimerHandler::timer_handler_)) {
    LOG(ERROR) << "start timer failed.";
    this->file_.release();
    this->handle_error_(done);
    return;
  }

  this->cv_.wait(lock);
  this->handle_result_(done, this->result_);

  return;
}
}  // namespace arm_manager
}  // namespace qrb