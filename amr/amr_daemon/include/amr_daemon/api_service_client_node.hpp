/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

 #ifndef AMR_DAEMON_API_SERVICE_CLIENT_NODE_HPP_
#define AMR_DAEMON_API_SERVICE_CLIENT_NODE_HPP_


#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/api.hpp"
#include "amr_daemon/amr_daemon_params.hpp"
#include "std_msgs/msg/u_int8.hpp"

using API = amr_interfaces::srv::API;
namespace amr_daemon
{

/**
 * @class amr_daemon::ApiServiceClientNode
 * @desc The ApiServiceClientNode create service client to send requests to
 * control the AMR.
 */
class ApiServiceClientNode : public rclcpp::Node
{
public:

  explicit ApiServiceClientNode();
  ~ApiServiceClientNode();

  /**
   * @desc Initialize AMR, AMR Controller starts working,
   * AmrDaemonService can call to send service request to AMR Controller.
   * @return true or false
   */
  bool init_amr();

  /**
   * @desc Release AMR, AMR Controller stops working,
   * AmrDaemonService calls to send service request to AMR Controller.
   * @return true or false
   */
  bool release_amr();

  /**
   * @desc Enable/disable developer mode
   * AmrDaemonService calls to send service request to AMR Controller.
   * @param enable_flag ture means eanble devloper mode
   */
  bool set_developer_mode(bool enable_flag);

  bool me_completed();

private:
  bool send_api_request(API::Request::SharedPtr request);
  bool wait_for_service();
  bool send_and_wait_for_request(API::Request::SharedPtr request);
  void init_client();

  std::shared_ptr<rclcpp::Client<API>> client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  bool response_result_;
  rclcpp::Logger logger_{ rclcpp::get_logger("api_service_client_node") };
};

}

#endif  // AMR_DAEMON_API_SERVICE_CLIENT_NODE_HPP_
