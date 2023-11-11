/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/api.hpp"
#include "nav_msgs/msg/path.hpp"
#include "api_service_server.h"
#include "control_center.h"


namespace amr_controller
{

APIServiceServer::APIServiceServer(
  ControlCenter * control_center,
  std::shared_ptr<AMRStateMachine> & state_machine,
  std::shared_ptr<DeveloperModeSubscriber> & dev_mode_sub,
  const rclcpp::NodeOptions & options)
: Node("api_server", options),
  state_machine_(state_machine),
  dev_mode_sub_(dev_mode_sub),
  control_center_(control_center)
{
  init_service();
}

APIServiceServer::~APIServiceServer()
{
}

void APIServiceServer::init_service()
{
  using namespace std::placeholders;
  srv_ptr_ = create_service<amr_interfaces::srv::API>(
        "api", std::bind(&APIServiceServer::handle_api, this, _1, _2, _3));
}

void APIServiceServer::handle_api(const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<amr_interfaces::srv::API::Request> request,
  std::shared_ptr<amr_interfaces::srv::API::Response> response) {

  int type = request->api_id;

  switch (type)
  {
    case this->INIT_AMR:
      control_center_->init_amr();
      break;
    case this->RELEASE_AMR:
      control_center_->release_amr();
      break;
    case this->ME_COMPLETED:
      control_center_->me_completed();
      break;
    case this->GET_MAP:
      //TODO get map
      break;
    case this->ENABLE_DEVELOPER_MODE:
    {
      bool val = request->developer_mode;
      dev_mode_sub_->set_developer_mode(val);
      break;
    }
    default:
      RCLCPP_INFO(
        this->get_logger(), "Incoming request api_id unknown");
      break;
  }
    RCLCPP_INFO(
      this->get_logger(), "Incoming request api_id: %s", api_to_string(request->api_id).c_str());
    response->result = true;
  return;
}

}