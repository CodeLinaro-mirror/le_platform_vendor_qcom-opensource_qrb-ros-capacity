/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_CARTOGRAPHER_SERVICE_CLIENT_HPP_
#define AMR_CONTROLLER_CARTOGRAPHER_SERVICE_CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "amr_interfaces/srv/me.hpp"
#include "cartographer_ros_msgs/msg/status_response.hpp"
#include "cartographer_ros_msgs/msg/status_code.hpp"

using ME = amr_interfaces::srv::ME;
namespace amr_controller
{
/**
 * @enum amr_daemon::MEAction
 * @desc Enum class representing action of me.
 */
enum class MEAction
{
  DESTORY_CARTOGRAPHER_AND_SAVE_MAP = 0, // destroy cartographer and save map
  LAUNCH_CARTOGRAPHER_AND_CLEAR_MAP = 1, // launch cartographer and clear map
};

/**
 * @class amr_controller::CartographerServiceClientNode
 * @desc The CartographerServiceClientNode create service client to send requests to
 * notify cartographer.
 */
class CartographerServiceClient:public rclcpp::Node
{
public:

  CartographerServiceClient();
  ~CartographerServiceClient();

  bool destroy_cartographer_and_save_map();
  bool launch_cartographer_and_clear_map();

private:
  bool send_me_request(ME::Request::SharedPtr request);
  bool wait_for_service();
  bool send_and_wait_for_request(ME::Request::SharedPtr request);
  void init_client();

  std::shared_ptr<rclcpp::Client<ME>> client_;
  std::mutex mtx_;
  std::condition_variable cv_;
  cartographer_ros_msgs::msg::StatusResponse response_result_;
  rclcpp::Logger logger_{rclcpp::get_logger("cartographer_service_client")};
};

}
#endif  // AMR_CONTROLLER_CARTOGRAPHER_SERVICE_CLIENT_HPP_
