/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "exception_subscriber.h"
#include "amr_state_machine.h"
#include "amr_interfaces/msg/exception.hpp"

namespace amr_controller
{

ExceptionSubscriber::ExceptionSubscriber(std::shared_ptr<AMRStateMachine> & state_machine)
  state_machine_(state_machine)
{
}

ExceptionSubscriber::~ExceptionSubscriber()
{
}

void ExceptionSubscriber::init_subscription()
{
}

void ExceptionSubscriber::subscriber_callback(const amr_interfaces::msg::Exception::SharedPtr msg)
{
}

} // namespace amr_controller
