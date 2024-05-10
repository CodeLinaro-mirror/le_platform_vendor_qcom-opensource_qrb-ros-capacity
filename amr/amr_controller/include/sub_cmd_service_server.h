/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_SUB_CMD_SERVER
#define AMR_CONTROLLER_SUB_CMD_SERVER

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/sub_cmd.hpp"
#include "amr_state_machine.h"
#include <mutex>
#include <condition_variable>
#include <memory>
#include <string>

namespace amr_controller
{

class SubCommand
{
public:
  const static int CANCEL = 1;
  const static int PAUSE = 2;
  const static int RESUME = 3;

  static std::string subcmd_to_string(int cmd)
  {
    std::string message;
    switch(cmd) {
      case CANCEL:
        message = "CANCEL";
        break;
      case PAUSE:
        message = "PAUSE";
        break;
      case RESUME:
        message = "RESUME";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

};

class SubCmdServer : public rclcpp::Node
{
private:
  rclcpp::Service<amr_interfaces::srv::SubCmd>::SharedPtr srv_ptr_;
  std::mutex *mtx_;
  std::condition_variable *cv_;
  bool *success_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  void init_service();
  void handle_sub_cmd(const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<amr_interfaces::srv::SubCmd::Request> request,
    std::shared_ptr<amr_interfaces::srv::SubCmd::Response> response);

public:
  SubCmdServer(
      std::mutex & mtx,
      std::condition_variable & cv,
      bool & success,
      std::shared_ptr<AMRStateMachine> & state_machine,
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SubCmdServer();
};
}

#endif