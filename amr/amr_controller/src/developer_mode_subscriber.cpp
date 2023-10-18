/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "developer_mode_subscriber.h"

namespace amr_controller
{
DeveloperModeSubscriber::DeveloperModeSubscriber()
{
}

DeveloperModeSubscriber::~DeveloperModeSubscriber()
{
}

void DeveloperModeSubscriber::init_subscription()
{
}

void DeveloperModeSubscriber::sub_callback()
{
}

void DeveloperModeSubscriber::send_debug_message(int msg)
{
}

void DeveloperModeSubscriber::set_developer_mode(bool val)
{
  enable_developer_mode_ = val;
}
} // namespace amr_controller
