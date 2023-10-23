/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "exception_subscriber.h"
#include "amr_state_machine.h"
#include "amr_interfaces/msg/exception.hpp"

namespace amr_controller
{

ExceptionSubscriber::ExceptionSubscriber(
  std::shared_ptr<AMRStateMachine> & state_machine, const rclcpp::NodeOptions & options)
  : Node("exception_sub",options),
  state_machine_(state_machine)
{
  init_subscription();
}

ExceptionSubscriber::~ExceptionSubscriber()
{

}

void ExceptionSubscriber::init_subscription()
{
  using namespace std::placeholders;
  sub_ = create_subscription<amr_interfaces::msg::Exception>(
    "exception", 10, std::bind(&ExceptionSubscriber::subscriber_callback, this, _1));
}

void ExceptionSubscriber::subscriber_callback(const amr_interfaces::msg::Exception::SharedPtr msg)
{
  int message;
  if(msg->amr_exception) {
    message = Message::AMR_EXCEPTION;
  } else {
    message = Message::AMR_NORMAL;
  }
  state_machine_->process_event(message, msg->error_code);
}
} // namespace amr_controller
