/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "control_center.h"
#include <iostream>

namespace amr_controller
{

ControlCenter::ControlCenter()
{
  executor_ = std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>(
              new rclcpp::executors::MultiThreadedExecutor());
  state_machine_ = std::shared_ptr<AMRStateMachine>(
              new AMRStateMachine(mtx_, cv_, sub_cmd_success_));
  dev_sub_ = std::shared_ptr<DeveloperModeSubscriber>(
              new DeveloperModeSubscriber(state_machine_));
  //TODO: change implemention due to interdependence
  api_server_ = std::shared_ptr<APIServiceServer>(
              new APIServiceServer(this, state_machine_, dev_sub_));
  executor_->add_node(dev_sub_);
  executor_->add_node(api_server_);
  RCLCPP_INFO(logger_, "Init api server node");
}

ControlCenter::~ControlCenter()
{
}

void ControlCenter::init_amr()
{
  init_node();
  init_module();
  state_machine_->init_amr();
}

void ControlCenter::release_amr()
{
  state_machine_->release_amr();
}

void ControlCenter::me_completed()
{
  state_machine_->me_completed();
}

void ControlCenter::init_node()
{
  if (exception_sub_ != NULL)
  {
    return;
  }
  exception_sub_ = std::shared_ptr<ExceptionSubscriber>(
               new ExceptionSubscriber(state_machine_));

  cmd_server_ = std::shared_ptr<CmdActionServer>(
               new CmdActionServer(state_machine_));

  sub_cmd_server_ = std::shared_ptr<SubCmdServer>(
               new SubCmdServer(mtx_, cv_, sub_cmd_success_, state_machine_));

  auto_mapper_client_ = std::shared_ptr<AutoMapperActionClient>(
               new AutoMapperActionClient(state_machine_));

  nav_client_ = std::shared_ptr<NavigatorActionClient>(
               new NavigatorActionClient(state_machine_));

  cartographer_service_client_ = std::shared_ptr<CartographerServiceClient>(
               new CartographerServiceClient());

  amr_mode_client_ = std::shared_ptr<AMRModeServiceClient>(
               new AMRModeServiceClient());

  low_power_ = std::shared_ptr<LowPowerManager>(
               new LowPowerManager(state_machine_, amr_mode_client_));

  amr_status_transporter_ = std::shared_ptr<AMRStatusTransporter>(
               new AMRStatusTransporter(low_power_));

  map_sub_ = std::shared_ptr<MapSubscriber>(
               new MapSubscriber(state_machine_, amr_status_transporter_));

  executor_->add_node(exception_sub_);
  executor_->add_node(cmd_server_);
  executor_->add_node(sub_cmd_server_);
  executor_->add_node(auto_mapper_client_);
  executor_->add_node(nav_client_);
  executor_->add_node(amr_status_transporter_);
  executor_->add_node(map_sub_);
  executor_->add_node(cartographer_service_client_);
  executor_->add_node(amr_mode_client_);
}

void ControlCenter::init_module()
{
  state_machine_->set_nav_client(nav_client_);
  state_machine_->set_auto_mapper_client(auto_mapper_client_);
  state_machine_->set_status_transporter(amr_status_transporter_);
  state_machine_->set_cartographer_client(cartographer_service_client_);
  state_machine_->set_amr_mode_client(amr_mode_client_);
}

}