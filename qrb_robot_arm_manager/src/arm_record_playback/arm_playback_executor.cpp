// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_record_playback/arm_playback_executor.hpp"
#include "utils/timer.hpp"
#include "qrb_robot_arm_manager/utils/common.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
constexpr ManipulatorControlParams default_ctl_param{ 2.0, 1.0, 0, 0 };
constexpr std::chrono::milliseconds default_plaback_wait_ms(30);

class ArmPlaybackTimerHandler
{
public:
  static void timer_handler(int signo)
  {
    if (signo == SIGUSR1 && ArmPlaybackTimerHandler::callback) {
      ArmPlaybackTimerHandler::callback();
    }
  }
  static std::function<void()> callback;
};

std::function<void()> ArmPlaybackTimerHandler::callback = nullptr;

inline void ArmPlaybackExecutor::publish_feedback_(
    ArmRecordPlaybackFeedback& feedback,
    std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  auto end = std::chrono::high_resolution_clock::now();
  feedback.elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  this->action_response_callback_->publish_feedback(feedback);
}

inline void ArmPlaybackExecutor::stop_action_()
{
  memset(&this->uuid_, 0, sizeof(this->uuid_));
  this->action_response_callback_ = nullptr;
  this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_ACTION_END, nullptr);
}

inline void ArmPlaybackExecutor::handle_error_()
{
  this->action_response_callback_->publish_result(false);
  this->stop_action_();
}

void ArmPlaybackExecutor::timer_handler_()
{
  {
    std::lock_guard<std::mutex> lock(this->cv_mutex_);
  }
  this->cv_.notify_one();
}

void ArmPlaybackExecutor::start_arm_playback(std::shared_ptr<StartArmPlaybackArg> arg)
{
  this->uuid_ = arg->uuid;
  this->action_response_callback_ = arg->action_response_callback;
  this->stop_ = false;

  std::vector<uint8_t> valid_ids;
  if (!this->file_manager_->check_id_file(arg->record_id, valid_ids) || valid_ids.empty()) {
    LOG(ERROR) << "check record id file failed or the id file has not been saved.";
    this->handle_error_();
    return;
  }

  auto file_path = this->file_manager_->get_file_path(this->arm_pose_file_suffix_, arg->record_id);
  cv::FileStorage file(file_path, cv::FileStorage::READ);
  if (!file.isOpened()) {
    LOG(ERROR) << "open record file failed.";
    this->handle_error_();
    return;
  }

  uint32_t pose_size = std::stoi(file["pose_size"]);
  uint32_t sample_rate = std::stoi(file["sample_rate"]);
  if (pose_size <= 0 || sample_rate <= 0 || sample_rate > MAX_RECORD_SAMPLE_RATE) {
    LOG(ERROR) << "invalid pose size or sample rate.";
    this->handle_error_();
    return;
  }

  ManipulatorSetControlMode set_control_mode{ DEFAULT_MANIPULATOR_ID,
                                              (int32_t)ManipulatorControlMode::CONTROLLING, false };
  if (!this->manipulator_control_manager_instance_.set_control_mode(set_control_mode) ||
      !set_control_mode.result) {
    LOG(ERROR) << "set control mode to controlling failed.";
    this->handle_error_();
    return;
  }

  uint32_t period_ns = SECOND_TO_NANO_CNT / sample_rate;

  std::unique_lock<std::mutex> lock(this->cv_mutex_);
  ArmPlaybackTimerHandler::callback = std::bind(&ArmPlaybackExecutor::timer_handler_, this);
  Timer timer;
  if (!timer.start_timer(1, period_ns, ArmPlaybackTimerHandler::timer_handler)) {
    LOG(ERROR) << "start timer failed.";
    file.release();
    this->handle_error_();
    return;
  }

  uint32_t pose_cnt = 0;
  bool result = true;
  ArmRecordPlaybackFeedback feedback;
  ManipulatorMoveJointPose move_joint_pose;
  move_joint_pose.manipulator_id = DEFAULT_MANIPULATOR_ID;
  move_joint_pose.control_params = default_ctl_param;
  auto start_time = std::chrono::high_resolution_clock::now();
  while (!this->stop_) {
    this->cv_.wait(lock);
    cv::FileNode node = file[this->arm_pose_name_prefix_ + std::to_string(pose_cnt++)];
    std::vector<double> joints_pose;
    for (auto pose : node) {
      joints_pose.push_back((double)pose);
    }
    int joints_num = joints_pose.size();
    move_joint_pose.joints_pose = std::move(joints_pose);
    move_joint_pose.joints_num = joints_num;
    move_joint_pose.result = false;
    if (!this->manipulator_control_manager_instance_.move_joint_pose(move_joint_pose,
                                                                     default_plaback_wait_ms) ||
        !move_joint_pose.result) {
      if (move_joint_pose.manipulator_id != DEFAULT_MANIPULATOR_ID) {
        LOG(WARNING) << "move joint pose timeout or failed.";
      }
    }
    this->publish_feedback_(feedback, start_time);

    if (pose_cnt >= pose_size) {
      break;
    }
  }

  if (pose_cnt < pose_size) {
    result = false;
  }
  timer.stop_timer();
  file.release();
  this->action_response_callback_->publish_result(result);
  this->stop_action_();

  return;
}

void ArmPlaybackExecutor::stop_arm_playback()
{
  this->stop_ = true;
}

ActionUuid ArmPlaybackExecutor::get_action_uuid()
{
  return this->uuid_;
}

}  // namespace arm_manager
}  // namespace qrb
