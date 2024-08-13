// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_record_playback/arm_playback_executor.hpp"
#include "base/timer.hpp"
#include "qrb_arm_manager/base/common.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
class ArmPlaybackTimerHandler
{
public:
  static void timer_handler_(int signo)
  {
    if (signo == SIGUSR1 && ArmPlaybackTimerHandler::callback) {
      ArmPlaybackTimerHandler::callback();
    }
  }
  static std::function<void()> callback;
};
std::function<void()> ArmPlaybackTimerHandler::callback = nullptr;

inline void ArmPlaybackExecutor::publish_feedback_(
    std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  auto end = std::chrono::high_resolution_clock::now();
  this->feedback_.elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  this->action_response_callback_->publish_feedback(this->feedback_);
}

inline void ArmPlaybackExecutor::stop_action_(bool& done)
{
  done = true;
  this->state_machine_instance.handle_state_machine_action_event(
      qrb::arm_manager::ArmServiceStateMachineEvent::ACTION_STOP,
      ActionCallback{ this->uuid_, nullptr });
}

inline void ArmPlaybackExecutor::handle_result_(bool& done, bool result)
{
  this->file_.release();
  this->action_response_callback_->publish_result(result);
  this->stop_action_(done);
}

inline void ArmPlaybackExecutor::handle_error_(bool& done)
{
  this->action_response_callback_->publish_result(false);
  this->stop_action_(done);
}

inline void ArmPlaybackExecutor::notify_thread_()
{
  this->timer_.stop_timer();
  {
    std::lock_guard<std::mutex> lock(this->cv_mutex_);
  }
  this->cv_.notify_one();
}

void ArmPlaybackExecutor::timer_handler_()
{
  if (!(*(this->stop_ptr_))) {
    cv::FileNode node =
        this->file_[this->arm_pose_name_prefix_ + std::to_string(this->pose_cnt_++)];
    std::vector<double> joints_pose;
    for (auto pose : node) {
      joints_pose.push_back((double)pose);
    }
    int joints_num = joints_pose.size();
    ManipulatorMoveJointPose move_joint_pose{ DEFAULT_MANIPULATOR_ID, ManipulatorControlParams(),
                                              std::move(joints_pose), joints_num, false };
    if (!this->manipulator_control_manager_instance_.move_joint_pose(move_joint_pose) ||
        !move_joint_pose.result) {
      LOG(ERROR) << "get joint pose failed.";
      this->result_ = false;
      this->notify_thread_();
      return;
    }
    this->publish_feedback_(this->start_time_);

    if (this->pose_cnt_ == this->pose_size_) {
      this->result_ = true;
      this->notify_thread_();
    }
  } else {
    this->result_ = false;
    this->notify_thread_();
  }

  return;
}

void ArmPlaybackExecutor::start_arm_playback(bool& stop, bool& done)
{
  ManipulatorSetControlMode set_control_mode{ DEFAULT_MANIPULATOR_ID,
                                              (int32_t)ManipulatorControlMode::CONTROLLING, false };
  if (!this->manipulator_control_manager_instance_.set_control_mode(set_control_mode) ||
      !set_control_mode.result) {
    LOG(ERROR) << "set control mode to controlling failed.";
    this->handle_error_(done);
    return;
  }

  std::vector<uint8_t> valid_ids;
  bool result = this->file_manager_->check_id_file(this->record_id_, valid_ids);
  if (!result || valid_ids.empty()) {
    LOG(ERROR) << "check record id file failed or the id file has not been saved.";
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
  cv::FileStorage file(file_path, cv::FileStorage::READ);
  if (!file.isOpened()) {
    LOG(ERROR) << "open record file failed.";
    this->handle_error_(done);
    return;
  }
  this->file_ = file;
  this->pose_size_ = std::stoi(this->file_["pose_size"]);
  this->sample_rate_ = std::stoi(this->file_["sample_rate"]);

  if (this->sample_rate_ <= 0 || this->sample_rate_ > MAX_RECORD_SAMPLE_RATE) {
    LOG(ERROR) << "invalid sample rate.";
    this->handle_error_(done);
    return;
  }

  if (this->pose_size_ > 0) {
    this->stop_ptr_ = &stop;
    uint32_t period_ns = SECOND_TO_NANO_CNT / this->sample_rate_;

    std::unique_lock<std::mutex> lock(this->cv_mutex_);
    ArmPlaybackTimerHandler::callback = std::bind(&ArmPlaybackExecutor::timer_handler_, this);
    this->start_time_ = std::chrono::high_resolution_clock::now();
    if (!this->timer_.start_timer(1, period_ns, ArmPlaybackTimerHandler::timer_handler_)) {
      LOG(ERROR) << "start timer failed.";
      this->file_.release();
      this->handle_error_(done);
      return;
    }

    this->cv_.wait(lock);
    this->handle_result_(done, this->result_);
  }

  return;
}

}  // namespace arm_manager
}  // namespace qrb
