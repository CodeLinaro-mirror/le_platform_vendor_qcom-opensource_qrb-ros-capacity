/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_API_SERVICE_SERVER
#define AMR_CONTROLLER_API_SERVICE_SERVER

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/api.hpp"
#include "control_center.h"
#include "developer_mode_subscriber.h"
#include "amr_state_machine.h"
#include <memory>
#include <string>

namespace amr_controller
{

class ControlCenter;

class APIServiceServer : public rclcpp::Node
{
private:
  rclcpp::Service<amr_interfaces::srv::API>::SharedPtr srv_ptr_;
  std::shared_ptr<AMRStateMachine> state_machine_;
  std::shared_ptr<DeveloperModeSubscriber> dev_mode_sub_;
  ControlCenter *control_center_;

  void init_service();
  void handle_api(const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<amr_interfaces::srv::API::Request> request,
    std::shared_ptr<amr_interfaces::srv::API::Response> response);

public:
  const static int INIT_AMR = 1;
  const static int RELEASE_AMR = 2;
  const static int GET_MAP = 3;
  const static int ENABLE_DEVELOPER_MODE = 11;
  const static int ME_COMPLETED = 12;
  APIServiceServer(
      ControlCenter * control_center,
      std::shared_ptr<AMRStateMachine> & state_machine,
      std::shared_ptr<DeveloperModeSubscriber> & dev_mode_sub,
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~APIServiceServer();

  static std::string api_to_string(int cmd)
  {
    std::string message;
    switch (cmd) {
      case INIT_AMR:
        message = "INIT_AMR";
        break;
      case RELEASE_AMR:
        message = "RELEASE_AMR";
        break;
      case GET_MAP:
        message = "GET_MAP";
        break;
      case ENABLE_DEVELOPER_MODE:
        message = "ENABLE_DEVELOPER_MODE";
        break;
      case ME_COMPLETED:
        message = "ME_COMPLETED";
        break;
      case 0:
        message = "[DEBUG] GET AMR STATE";
        break;
      default:
        message = "INVAILD API";
        break;
    }
    return message;
  }
};
}
#endif