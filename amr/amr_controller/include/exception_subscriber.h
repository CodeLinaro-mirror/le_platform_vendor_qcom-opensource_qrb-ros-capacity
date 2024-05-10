/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_EXCEPTION_SUB
#define AMR_CONTROLLER_EXCEPTION_SUB

#include "rclcpp/rclcpp.hpp"
#include "amr_state_machine.h"
#include "amr_interfaces/msg/exception.hpp"
#include <memory>

namespace amr_controller{

class ExceptionSubscriber : public rclcpp::Node
{
private:
  rclcpp::Subscription<amr_interfaces::msg::Exception>::SharedPtr sub_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  void subscriber_callback(const amr_interfaces::msg::Exception::SharedPtr msg);
  void init_subscription();

public:
  ExceptionSubscriber(
      std::shared_ptr<AMRStateMachine> & state_machine,
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ExceptionSubscriber();

};

}

#endif