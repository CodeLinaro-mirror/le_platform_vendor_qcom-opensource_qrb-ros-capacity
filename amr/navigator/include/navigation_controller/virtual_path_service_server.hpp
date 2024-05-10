/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */


#ifndef VIRTUAL_PATH_SERVICE_SERVER_HPP_
#define VIRTUAL_PATH_SERVICE_SERVER_HPP_

#include "rclcpp/rclcpp.hpp"

#include "navigator_interfaces/srv/virtual_path.hpp"
#include "virtual_path_manager.hpp"
#include "common/common.hpp"

using VirtualPathService = navigator_interfaces::srv::VirtualPath;

namespace navigator
{
/**
 * @class navigation_controller::VirtualPathServiceServer
 * @desc The VirtualPathServiceServer create service server to receive requests
 * from amr_daemon.
 */
class VirtualPathServiceServer : public rclcpp::Node
{
public:
  VirtualPathServiceServer(
    std::shared_ptr<VirtualPathManager>& manager
  );

  ~VirtualPathServiceServer();

private:
  void init_server();

  void receive_request(const std::shared_ptr<VirtualPathService::Request> request,
                       std::shared_ptr<VirtualPathService::Response> response);

  std::shared_ptr<rclcpp::Service<VirtualPathService>> service_;
  std::shared_ptr<VirtualPathManager> virtual_path_manager_;
  rclcpp::Logger logger_{ rclcpp::get_logger("virtual_path_service_server") };
};
}//namespace navigator
#endif//VIRTUAL_PATH_SERVICE_SERVER_HPP_