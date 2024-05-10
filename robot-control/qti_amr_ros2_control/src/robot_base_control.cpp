// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_ros2_control/robot_base_control.hpp"

#include <memory>

#include "rclcpp/executors/multi_threaded_executor.hpp"

namespace qti_amr_robot_control
{
namespace ros2_control
{
RobotBaseControlComponent::RobotBaseControlComponent(const rclcpp::NodeOptions& options)
  : rclcpp::Node("qti_amr_robot_base", options)
{
}

void RobotBaseControlComponent::run()
{
  auto node_ptr = shared_from_this();

  watchdog_ = std::make_shared<Watchdog>(node_ptr);
  if (!watchdog_->reset_robot_base()) {
    RCLCPP_ERROR(this->get_logger(), "RobotBaseControl: reset robot base failed");
    return;
  }

  parameter_ctl_ = std::make_shared<ParameterController>(node_ptr);
  parameter_ctl_->load_parameters();
  if (!parameter_ctl_->download_parameters()) {
    RCLCPP_ERROR(this->get_logger(), "RobotBaseControl: download parameters failed");
    return;
  }

  time_ctl_ = std::make_shared<TimeController>(node_ptr);
  time_ctl_->keep_time_sync();

  sensor_ctl_ = std::make_shared<SensorController>(node_ptr);
  sensor_ctl_->run();

  client_ctl_ = std::make_shared<ClientController>(node_ptr);
  client_ctl_->run();

  motion_ctl_ = std::make_shared<MotionController>(node_ptr);
  motion_ctl_->run();

  odom_ctl_ = std::make_shared<OdomController>(node_ptr);
  odom_ctl_->run();

  emergency_ctl_ = std::make_shared<EmergencyController>(node_ptr);
  emergency_ctl_->run();

  charger_ctl_ = std::make_shared<ChargerController>(node_ptr);
  charger_ctl_->run();

  exception_ctl_ = std::make_shared<ExceptionController>(node_ptr);
  exception_ctl_->run();

  // watchdog_->start_watch();
}

void RobotBaseControlComponent::shutdown()
{
  motion_ctl_->stop();
  watchdog_->shutdown_robot_base();
}

}  // namespace ros2_control
}  // namespace qti_amr_robot_control

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::executors::MultiThreadedExecutor exec;
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);

  auto robot_base_node =
      std::make_shared<qti_amr_robot_control::ros2_control::RobotBaseControlComponent>(options);
  exec.add_node(robot_base_node);
  robot_base_node->run();

  exec.spin();

  robot_base_node->shutdown();
  rclcpp::shutdown();

  return 0;
}
