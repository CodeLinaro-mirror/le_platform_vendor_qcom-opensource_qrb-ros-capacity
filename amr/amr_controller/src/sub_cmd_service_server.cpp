/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/sub_cmd.hpp"
#include "sub_cmd_service_server.h"
#include "amr_state_machine.h"
#include <mutex>
#include <condition_variable>

//sendSubCmd这个API可以有返回值，这样statusCommand的回调只有cmd能回调到
namespace amr_controller
{

SubCmdServer::SubCmdServer(std::mutex & mtx, std::condition_variable & cv, bool & success,
    std::shared_ptr<AMRStateMachine> & state_machine, const rclcpp::NodeOptions & options)
: Node("sub_cmd_server", options),
  mtx_(&mtx),
  cv_(&cv),
  success_(&success),
  state_machine_(state_machine)
{
  init_service();
}

SubCmdServer::~SubCmdServer()
{
}

void SubCmdServer::init_service()
{
  using namespace std::placeholders;
  srv_ptr_ = this->create_service<amr_interfaces::srv::SubCmd>(
          "sub_cmd", std::bind(&SubCmdServer::handle_sub_cmd, this, _1, _2, _3));
}

void SubCmdServer::handle_sub_cmd(const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<amr_interfaces::srv::SubCmd::Request> request,
  std::shared_ptr<amr_interfaces::srv::SubCmd::Response> response)
{
  std::unique_lock<std::mutex>lck(*mtx_);
  (void)request_header;
  int cmd = request->subcommand;
  RCLCPP_INFO(this->get_logger(),
      "Incoming request sub cmd: %s", (SubCommand::subcmd_to_string(cmd)).c_str());
  if (cmd == SubCommand::CANCEL) {
    cmd = Message::CANCEL;
  } else if (cmd == SubCommand::PAUSE) {
    cmd = Message::PAUSE;
  } else if (cmd == SubCommand::RESUME) {
    cmd = Message::RESUME;
  } else {
    RCLCPP_INFO(this->get_logger(), "error: unkown sub command");
    return;
  }
  state_machine_->process_sub_cmd(cmd);
  cv_->wait(lck);
  response->result = *success_;
}

}