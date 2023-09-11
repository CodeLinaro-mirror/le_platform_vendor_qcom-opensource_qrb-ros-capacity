/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <thread>
#include <iostream>
#include <chrono>

#include "amr_interfaces/srv/api.hpp"
#include "amr_interfaces/srv/sub_cmd.hpp"
#include "amr_interfaces/action/cmd.hpp"
#include "amr_interfaces/msg/amr_status.hpp"
#include "amr_interfaces/msg/battery_info.hpp"
#include "amr_interfaces/msg/exception.hpp"
#include "amr_interfaces/action/ae.hpp"
#include <vector>


using Cmd = amr_interfaces::action::Cmd;
using AE = amr_interfaces::action::AE;

using namespace std::chrono_literals;
class Test
{
public:
explicit Test()
{
}

private:

void test_callback()
{
}

void send_map()
{
}

void send_infrared_signal()
{
}

void send_api_test(int case_)// init_amr:1, release_amr:2, get_map:3
{
}

void send_sub_cmd_test(int case_)// cancel:1, pasue:2, resume:3
{

}

void send_cmd_test(int case_)//AE:1, P2P:2, FOLLOWPATH:3
{
}

void goal_response_callback()
{
}

void feedback_callback()
{
}

void result_callback()
{
}

void send_exception(bool exception)
{
}

void send_battery_status(int power_level)
{
}

void amr_status_callback(const amr_interfaces::msg::AMRStatus::SharedPtr msg)
{
}

void handle_ae_accepted()
{
}

void execute_ae()
{
}

void handle_p2p_accepted()
{
}

void execute_p2p()
{
}

void handle_follow_accepted()
{
}

void execute_follow()
{
}
};



int main(int argc, char* argv[])
{
  return 0;
}
