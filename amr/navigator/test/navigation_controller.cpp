/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <thread>
#include <iostream>
#include <chrono>
#include <string>

#include "amr_interfaces/msg/exception.hpp"
#include "navigator_interfaces/srv/me.hpp"

#include <vector>


// 1. exception publisher
using Exception = amr_interfaces::msg::Exception;

// 2. follow path action client

// 3. navigation action client

// 4. me service client
using ME = navigator_interfaces::srv::ME;

// 5. tf publisher

// test case
// test cmd: ros2 topic pub --once /navigation_test std_msgs/msg/Int16 "{data: 11}"
const int case_FollowPath = 1;
const int case_FollowPath_request_start = 11;
const int case_FollowPath_request_stop = 12;

const int case_Navigation = 2;
const int case_Navigation_request_start = 21;
const int case_Navigation_request_stop = 22;

const int case_Exception = 3;
const int case_Exception_send_exception = 31;
const int case_Exception_send_normal = 32;

const int case_ME = 4;
const int case_ME_add_narrow_area = 41;
const int case_ME_add_narrow_point = 42;
const int case_ME_add_current_point = 43;
const int case_ME_delete_narrow_area_with_index = 44;
const int case_ME_delete_all_narrow_area = 45;
const int case_ME_delete_one_point = 46;
const int case_ME_delete_current_point = 47;
const int case_ME_delete_points_with_index = 48;

const int case_TF = 5;
const int case_TF_update_pose = 51;
const int case_TF_update_to_end_pose = 52;

int pose_update_index_ = 0;

class Test
{
public:
  Test()
  {
  }

private:

  void test_callback()
  {
  }

  // const int case_FollowPath = 1;
  // const int case_FollowPath_request_start = 11;
  // const int case_FollowPath_request_stop = 12;
  void send_follow_path_test(int case_)
  {
  }

  // const int case_Navigation = 2;
  // const int case_Navigation_request_start = 21;
  // const int case_Navigation_request_stop = 22;
  void send_navigation_test(int case_)// start_navigation:1, stop_navigation:2
  {
  }

  // const int case_Exception = 3;
  // int case_Exception_send_exception = 31;
  // int case_Exception_send_normal = 32;
  void send_exception_test(int case_)
  {
  }

  // const int case_ME = 4;
  // int case_ME_add_narrow_area = 41;
  // int case_ME_add_narrow_point = 42;
  // int case_ME_add_current_point = 43;
  // int case_ME_delete_narrow_area_with_index = 44;
  // int case_ME_delete_all_narrow_area = 45;
  // int case_ME_delete_one_point = 46;
  // int case_ME_delete_points_with_index = 47;
  void send_me_test(int case_)
  {
  }

  // const int case_TF = 5;
  // int case_TF_update_pose = 51;
  // int case_TF_update_to_end_pose = 52;
  void send_TF_test(int case_) {
  }
};

int main(int argc, char* argv[])
{

  return 0;
}