/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "arm_daemon/arm_daemon.hpp"

#include <string>
#include <iostream>
#include <cstdlib>

#include "arm_daemon/arm_service_server_node.hpp"
#include "arm_manager/arm_manager.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"

#define ARM_IP_DEFAUL "10.20.17.1"
#define ARM_LEBAI_HAL

namespace arm_service
{
namespace arm_ros2_control
{
ARMDaemon::ARMDaemon(const rclcpp::NodeOptions& options) : rclcpp::Node("qti_arm_daemon", options)
{
}

/* Create service and arm manager */
void ARMDaemon::run()
{
  auto node_ptr = shared_from_this();

  /* Init arm hal */
#ifdef ARM_LEBAI_HAL
  robot_arm_ = std::make_shared<arm_manager::ARMLebai>();

#else
  RCLCPP_ERROR(this->get_logger(), "ARMDaemon: no arm hal defined");
  return;
#endif

  /* Get ARM IP address */
  std::string arm_ip(ARM_IP_DEFAUL);
  const char* ip_env = std::getenv("ARM_IP");
  if (ip_env != nullptr) {
        arm_ip = ip_env;
  }

  if (false == robot_arm_->arm_init((const std::string)arm_ip)) {
    RCLCPP_ERROR(this->get_logger(), "ARMDaemon: arm init failed");
    return;
  }

  /*init arm ros2 control */
  arm_ros2_server_ = std::make_shared<ARMRosServer>(node_ptr, robot_arm_);
  arm_ros2_server_->run();
}

void ARMDaemon::shutdown()
{
  robot_arm_->arm_release();
}

}  // namespace arm_ros2_control
}  // namespace arm_service

/**********************************main***************************************/
int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::executors::MultiThreadedExecutor exec;
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);

  auto arm_daemon_node = std::make_shared<arm_service::arm_ros2_control::ARMDaemon>(options);
  exec.add_node(arm_daemon_node);
  arm_daemon_node->run();

  exec.spin();

  arm_daemon_node->shutdown();
  rclcpp::shutdown();
  return 0;
}
