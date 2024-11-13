// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_machine/motion_machine.hpp"

namespace qrb
{
namespace motion_manager
{

MotionMachine::MotionMachine(std::shared_ptr<PlannerController> planner) : planner_(planner)
{
  std::cout << "MotionMachine  create" << std::endl;
  init_machine();
}

MotionMachine::~MotionMachine()
{
  std::cout << "MotionMachine  destroy" << std::endl;
  working_ = false;
  queue_.notify();
  if (machine_thread_->joinable()) {
    machine_thread_->join();
  }
}

void MotionMachine::process_motion_start_command(std::shared_ptr<MotionInfo> motion_info,
    int request_id,
    machine_command_callback_func_t callback)
{
  std::cout << "MotionMachine  process_motion_start_command" << std::endl;
  Message msg;
  msg.type = Message::MOTION_START_COMMAND;
  msg.motion_info = motion_info;
  msg.cb = callback;
  msg.request_id = request_id;

  queue_.push(msg);
}

void MotionMachine::process_motion_stop_command(int request_id)
{
  std::cout << "MotionMachine  process_motion_stop_command request_id:" << request_id << std::endl;
  Message msg;
  msg.type = Message::MOTION_STOP_COMMAND;
  msg.cb = nullptr;
  queue_.push(msg);
}

void MotionMachine::process_motion_end_command()
{
  std::cout << "MotionMachine  process_motion_end_command" << std::endl;
  Message msg;
  msg.type = Message::MOTION_END_COMMAND;
  msg.cb = nullptr;
  queue_.push(msg);
}

void MotionMachine::process_abnormal_command()
{
  std::cout << "MotionMachine  process_abnormal_command" << std::endl;
  Message msg;
  msg.type = Message::ABNORMAL_COMMAND;
  msg.cb = nullptr;
  queue_.push(msg);
}

void MotionMachine::process_normal_command()
{
  std::cout << "MotionMachine  process_normal_command" << std::endl;
  Message msg;
  msg.type = Message::NORMAL_COMMAND;
  msg.cb = nullptr;
  queue_.push(msg);
}

void MotionMachine::init_machine()
{
  std::cout << "MotionMachine  init_machine" << std::endl;
  old_state_ = MACHINE_STATE::IDLE;
  current_state_ = MACHINE_STATE::IDLE;
  std::cout << "init machine to IDLE" << std::endl;
  // register planner motion end callback
  motion_end_callback_func_t end_callback = [&]() { process_motion_end_command(); };

  planner_->register_motion_end_callback(end_callback);

  // create/start thread
  machine_thread_ =
      std::make_shared<std::thread>(std::mem_fn(&MotionMachine::handle_message), this);
}

void MotionMachine::handle_message()
{
  std::cout << "MotionMachine  handle_message" << std::endl;
  Message msg;
  msg.type = 0;
  bool result = true;
  while (working_) {
    queue_.wait(msg);
    result = update_machine_state(msg);
    if (!result) {
      handle_message_failed(msg);
      continue;
    }
  }
}

void MotionMachine::handle_message_failed(Message message)
{
  std::cout << "MotionMachine  handle_message_failed message.type:"
            << Message::msg_to_string(message.type) << std::endl;
}

bool MotionMachine::update_machine_state(Message message)
{
  std::cout << "MotionMachine  message.type:" << Message::msg_to_string(message.type) << std::endl;

  switch (message.type) {
    case Message::MOTION_START_COMMAND:
      if (current_state_ == MACHINE_STATE::IDLE) {
        return enter_on_motion_state(message);
      } else {
        if (message.cb != nullptr) {
          std::cout << "current state is not idle, start motion failed" << std::endl;
          message.cb(
              message.request_id, (message.motion_info)->motion_type, COMMAND_STATUS::START_FAILED);
        }
        return false;
      }
      break;
    case Message::MOTION_STOP_COMMAND:
      if (current_state_ == MACHINE_STATE::ON_MOTION) {
        return enter_idle_state();
      } else {
        return false;
      }
      break;
    case Message::MOTION_END_COMMAND:
      if (current_state_ == MACHINE_STATE::ON_MOTION) {
        return enter_idle_state();
      } else {
        return false;
      }
      break;
    case Message::ABNORMAL_COMMAND:
      if (current_state_ != MACHINE_STATE::ABNORMAL) {
        return enter_abnormal_state();
      } else {
        std::cout << "MotionMachine  current state is already ABNORMAL" << std::endl;
        return false;
      }
      break;
    case Message::NORMAL_COMMAND:
      if (current_state_ == MACHINE_STATE::ABNORMAL) {
        return enter_idle_state();
      } else {
        return false;
      }
      break;
    default:
      std::cout << "MotionMachine  message type not support" << std::endl;
      return false;
      break;
  }
}

bool MotionMachine::enter_on_motion_state(Message message)
{
  std::cout << "MotionMachine  enter_on_motion_state" << std::endl;

  // create planner
  bool result = planner_->create_planner(message.motion_info);
  if (!result) {
    std::cerr << "MotionMachine  create_planner failed" << std::endl;
    if (message.cb) {
      message.cb(
          message.request_id, (message.motion_info)->motion_type, COMMAND_STATUS::START_FAILED);
    }
    return false;
  }

  // change state
  old_state_ = current_state_;
  current_state_ = MACHINE_STATE::ON_MOTION;
  std::cout << "MotionMachine  change machine state to ON_MOTION" << std::endl;

  current_motion_message_ = message;
  // notify machine_command_callback_func_t
  if (message.cb) {
    message.cb(message.request_id, (message.motion_info)->motion_type, COMMAND_STATUS::ON_START);
  }

  // notify callback
  notify_state_change(old_state_, current_state_);
  return true;
}

bool MotionMachine::enter_idle_state()
{
  std::cout << "MotionMachine  enter_idle_state" << std::endl;

  // destroy planner
  if (current_state_ == MACHINE_STATE::ON_MOTION) {
    bool result = planner_->destroy_planner();
    if (!result) {
      std::cerr << "MotionMachine  destroy planner failed" << std::endl;
      return false;
    }

    // notify machine_command_callback_func_t
    if (current_motion_message_.cb) {
      current_motion_message_.cb(current_motion_message_.request_id,
          (current_motion_message_.motion_info)->motion_type, COMMAND_STATUS::END);
    }
  }

  // change state
  old_state_ = current_state_;
  current_state_ = MACHINE_STATE::IDLE;
  std::cout << "MotionMachine  change machine state to IDLE" << std::endl;

  // notify callback
  notify_state_change(old_state_, current_state_);
  return true;
}

bool MotionMachine::enter_abnormal_state()
{
  std::cout << "MotionMachine  enter_abnormal_state" << std::endl;

  // destroy planner
  if (current_state_ == MACHINE_STATE::ON_MOTION) {
    bool result = planner_->destroy_planner();
    if (!result) {
      std::cerr << "MotionMachine  destroy planner failed" << std::endl;
      return false;
    }

    if (current_motion_message_.cb) {
      current_motion_message_.cb(current_motion_message_.request_id,
          (current_motion_message_.motion_info)->motion_type, COMMAND_STATUS::END);
    }
  }

  // change state
  old_state_ = current_state_;
  current_state_ = MACHINE_STATE::ABNORMAL;
  std::cout << "MotionMachine  change machine state to ABNORMAL" << std::endl;

  // notify callback
  notify_state_change(old_state_, current_state_);
  return true;
}

void MotionMachine::register_state_change_callback(state_change_callback_func_t cb)
{
  std::cout << "MotionMachine  register_state_change_callback" << std::endl;
  state_change_cb_.push_back(cb);
}

void MotionMachine::notify_state_change(MACHINE_STATE old_state, MACHINE_STATE current_state)
{
  std::cout << "MotionMachine  notify_state_change" << std::endl;

  for (auto it : state_change_cb_) {
    it(old_state, current_state);
  }
}

}  // namespace motion_manager
}  // namespace qrb