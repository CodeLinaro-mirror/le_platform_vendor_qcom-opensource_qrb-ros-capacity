/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_CONTROL_CENTER
#define AMR_CONTROLLER_CONTROL_CENTER

#include "api_service_server.h"
#include "cmd_action_server.h"
#include "sub_cmd_service_server.h"
#include "amr_state_machine.h"
#include "amr_status_transporter.h"
#include "auto_mapper_action_client.h"
#include "map_subscriber.h"
#include "exception_subscriber.h"
#include "developer_mode_subscriber.h"
#include "low_power_manager.h"
#include "navigator_action_client.h"
#include "amr_mode_service_client.h"
#include <mutex>
#include <condition_variable>
#include <memory>

namespace amr_controller{

class APIServiceServer;

class ControlCenter
{
private:
  std::mutex mtx_;
  std::condition_variable cv_;
  bool sub_cmd_success_;
  std::shared_ptr<AMRStateMachine> state_machine_;
  std::shared_ptr<APIServiceServer> api_server_;
  std::shared_ptr<DeveloperModeSubscriber> dev_sub_;

  std::shared_ptr<CmdActionServer> cmd_server_;
  std::shared_ptr<SubCmdServer> sub_cmd_server_;
  std::shared_ptr<AMRStatusTransporter> amr_status_transporter_;
  std::shared_ptr<AutoMapperActionClient> auto_mapper_client_;
  std::shared_ptr<NavigatorActionClient> nav_client_;
  std::shared_ptr<MapSubscriber> map_sub_;
  std::shared_ptr<ExceptionSubscriber> exception_sub_;
  std::shared_ptr<LowPowerManager> low_power_;
  std::shared_ptr<CartographerServiceClient> cartographer_service_client_;
  std::shared_ptr<AMRModeServiceClient> amr_mode_client_;

  void init_node();
  void init_module();
  rclcpp::Logger logger_{rclcpp::get_logger("control_center")};

public:
  void init_amr();
  void release_amr();
  void me_completed();
  ControlCenter();
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  ~ControlCenter();
};

}

#endif