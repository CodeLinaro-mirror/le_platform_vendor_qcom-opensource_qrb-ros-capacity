/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

 #ifndef AMR_DAEMON_SUB_CMD_SERVICE_CLIENT_NODE_HPP_
#define AMR_DAEMON_SUB_CMD_SERVICE_CLIENT_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "amr_interfaces/srv/sub_cmd.hpp"
#include "amr_daemon/amr_daemon_params.hpp"

using SubCmd = amr_interfaces::srv::SubCmd;

namespace amr_daemon
{

class SubCmdServiceClientNode : public rclcpp::Node
{
  public:
    SubCmdServiceClientNode();
    ~SubCmdServiceClientNode();

    bool handle_sub_cmd(uint8_t sub_cmd);

  private:
    std::shared_ptr<rclcpp::Client<SubCmd>> client_;
    std::mutex mtx_;
    std::condition_variable cv_;
    bool response_result_;

    bool wait_for_service();
    bool send_and_wait_for_request(SubCmd::Request::SharedPtr request);
    void init_client();
};

}

#endif  // AMR_DAEMON_SUB_CMD_SERVICE_CLIENT_NODE_HPP_