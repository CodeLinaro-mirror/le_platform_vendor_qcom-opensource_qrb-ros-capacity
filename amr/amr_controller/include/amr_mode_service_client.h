/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AMR_MODE_SERVICE_CLIENT
#define AMR_CONTROLLER_AMR_MODE_SERVICE_CLIENT

#include <condition_variable>
#include <mutex>

#include "amr_interfaces/srv/amr_mode.hpp"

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

class AMRModeServiceClient
{
private:
  std::mutex mtx_;
  std::condition_variable cv_;
  bool execute_resulte_;

  void send_request(const amr_interfaces::srv::AMRMode::Request::SharedPtr request);

public:
  bool change_mode(AMRControlMode cm);
  bool reset_odometer();
  explicit AMRModeServiceClient();
  ~AMRModeServiceClient();
};
}//namespace amr_controller
#endif
