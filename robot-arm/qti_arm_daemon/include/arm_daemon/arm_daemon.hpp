/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef ARM_DAEMON_HPP_
#define ARM_DAEMON_HPP_

#include <mutex>
#include <string.h>
#include <map>
#include <memory>
#include <condition_variable>
#include <pthread.h>

#include "rclcpp/rclcpp.hpp"

#include "arm_manager/arm_lebai.hpp"
#include "arm_manager/arm_manager.hpp"
#include "arm_daemon/arm_service_server_node.hpp"

namespace arm_service
{
namespace arm_ros2_control
{
class ARMDaemon : public rclcpp::Node
{
public:
  explicit ARMDaemon(const rclcpp::NodeOptions& options);
  void run();
  void shutdown();

private:
  std::shared_ptr<arm_manager::ARMManager> robot_arm_;
  std::shared_ptr<arm_ros2_control::ARMRosServer> arm_ros2_server_;
};

}  // namespace arm_service
}  // namespace qti_amr_robot_control

#endif  // ARM_DAEMON_HPP_
