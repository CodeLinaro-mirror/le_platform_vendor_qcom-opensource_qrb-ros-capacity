/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/reduced_twist_service_client.hpp"

#include <chrono>
#include <functional>
#include <iostream>
#include <memory>

using namespace std::chrono_literals;

namespace navigator
{
ReducedTwistServiceClient::ReducedTwistServiceClient()
{
}

ReducedTwistServiceClient::~ReducedTwistServiceClient()
{
}

void ReducedTwistServiceClient::send_request(
    const navigator_interfaces::srv::ReducedTwist::Request::SharedPtr request)
{
}

bool ReducedTwistServiceClient::adjust_angle(double adjusted_angle)
{
  return execute_resulte_;
}

bool ReducedTwistServiceClient::change_mode(int mode)  // 1: 位置, 2: 速度
{
  return execute_resulte_;
}

bool ReducedTwistServiceClient::adjust_linear_odom(double adjusted_linear_odom)
{
  return execute_resulte_;
}
}//namespace navigator
