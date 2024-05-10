/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AMR_MODE_SERVICE_CLIENT
#define AMR_CONTROLLER_AMR_MODE_SERVICE_CLIENT

#include <condition_variable>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "qti_amr_ros2_control_interfaces/srv/set_control_mode.hpp"

using SetControlMode = qti_amr_ros2_control_interfaces::srv::SetControlMode;

namespace amr_controller
{
/**
 * @enum amr_controller::AMRControlMode
 * @desc Enum class representing mode of amr control.
 */
enum class AMRControlMode
{
  Remote_Controller = 1, //Control AMR moving by remote controller
  Navigation = 2, //Control AMR moving by navigator
};

class AMRModeServiceClient : public rclcpp::Node
{
private:
  rclcpp::Client<SetControlMode>::SharedPtr client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  bool execute_result_;
  rclcpp::Logger logger_{ rclcpp::get_logger("amr_mode_service_client") };

  void send_request(const SetControlMode::Request::SharedPtr request);

public:
  bool change_mode(uint8_t mode);
  bool reset_odometer();
  explicit AMRModeServiceClient(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~AMRModeServiceClient();
};
}//namespace amr_controller
#endif
