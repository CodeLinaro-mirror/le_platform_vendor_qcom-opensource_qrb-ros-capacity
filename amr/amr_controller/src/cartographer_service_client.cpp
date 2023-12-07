/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "cartographer_service_client.h"

constexpr char const * node_name = "cartographer_service_client";
constexpr char const * service_name = "me";

namespace amr_controller
{
CartographerServiceClient::CartographerServiceClient()
{
}

CartographerServiceClient::~CartographerServiceClient()
{
}

bool CartographerServiceClient::destroy_cartographer_and_save_map()
{
  return true;
}


bool CartographerServiceClient::launch_cartographer_and_clear_map()
{
  return true;
}

bool CartographerServiceClient::send_me_request(auto request)
{
  return true;
}

bool CartographerServiceClient::wait_for_service()
{
  return true;
}

bool CartographerServiceClient::send_and_wait_for_request(auto request)
{
  return response_result_;
}

void CartographerServiceClient::init_client()
{
}
}