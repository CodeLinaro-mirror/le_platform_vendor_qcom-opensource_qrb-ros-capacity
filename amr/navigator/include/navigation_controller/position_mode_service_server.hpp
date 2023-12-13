/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef POSITION_MODE_SERVICE_SERVER_HPP_
#define POSITION_MODE_SERVICE_SERVER_HPP_

#include "rclcpp/rclcpp.hpp"

#include "navigator_interfaces/srv/position_mode.hpp"
#include "reduced_twist_service_client.hpp"
#include "common/common.hpp"

using PositionMode = navigator_interfaces::srv::PositionMode;

namespace navigator
{
/**
 * @class navigation_controller::PositionModeServiceServer
 * @desc The PositionModeServiceServer create service server to receive requests
 * from amr_daemon.
 */
class PositionModeServiceServer : public rclcpp::Node
{
public:
  PositionModeServiceServer(
    std::shared_ptr<ReducedTwistServiceClient>& rejuced_twist
  );

  ~PositionModeServiceServer();

  void update_current_point(point_2d& current_point);

private:
  void init_server();

  void receive_request(const std::shared_ptr<PositionMode::Request> request,
                       std::shared_ptr<PositionMode::Response> response);


  void get_current_point(point_2d& current_point);

  void acquire_point_lock();

  void release_point_lock();

  std::shared_ptr<rclcpp::Service<PositionMode>> service_;
  std::shared_ptr<ReducedTwistServiceClient> reduced_twist_;
  std::mutex point_mtx_;
  point_2d current_point_;
  rclcpp::Logger logger_{ rclcpp::get_logger("position_mode_service_server") };
};

}//namespace navigator

#endif//POSITION_MODE_SERVICE_SERVER_HPP_
