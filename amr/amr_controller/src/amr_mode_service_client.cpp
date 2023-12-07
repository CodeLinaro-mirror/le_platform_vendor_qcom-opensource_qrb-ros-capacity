/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_mode_service_client.h"

#include <chrono>
#include <functional>
#include <iostream>
#include <memory>

using namespace std::chrono_literals;

namespace amr_controller
{
AMRModeServiceClient::AMRModeServiceClient()
{
}

AMRModeServiceClient::~AMRModeServiceClient()
{
}

void AMRModeServiceClient::send_request(
    const amr_interfaces::srv::AMRMode::Request::SharedPtr request)
{
}

bool AMRModeServiceClient::change_mode(AMRControlMode cm)
{
  return execute_resulte_;
}

bool AMRModeServiceClient::reset_odometer()
{
  return execute_resulte_;
}
}//namespace amr_controller
