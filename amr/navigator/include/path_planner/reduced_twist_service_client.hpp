/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_REDUCED_TWIST_SERVICE_CLIENT
#define NAVIGATOR_REDUCED_TWIST_SERVICE_CLIENT

#include <condition_variable>
#include <mutex>

#include "navigator_interfaces/srv/reduced_twist.hpp"


namespace navigator
{
class ReducedTwistServiceClient
{
private:

  std::mutex mtx_;
  std::condition_variable cv_;
  bool execute_resulte_;

  void send_request(const navigator_interfaces::srv::ReducedTwist::Request::SharedPtr request);

public:
  bool adjust_angle(double adjusted_angle);
  bool change_mode(int mode);
  bool adjust_linear_odom(double adjusted_linear_odom);
  explicit ReducedTwistServiceClient();
  ~ReducedTwistServiceClient();
};

}//namespace navigator
#endif
