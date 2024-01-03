/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_MAP_SUB
#define AMR_CONTROLLER_MAP_SUB

#include "rclcpp/rclcpp.hpp"
#include "amr_status_transporter.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "amr_state_machine.h"
#include <memory>

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

namespace amr_controller
{

class MapSubscriber : public rclcpp::Node
{
private:
  rclcpp::Subscription<OccupancyGrid>::SharedPtr sub_;
  std::shared_ptr<AMRStatusTransporter> amr_status_transporter_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  void init_subscription();
  bool read_map();
  void save_map(OccupancyGrid map);
  int receive_map_count_ = 0;

public:
  MapSubscriber(
      std::shared_ptr<AMRStateMachine> & state_machine,
      std::shared_ptr<AMRStatusTransporter> & amr_status_transporter,
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MapSubscriber();
  void subscriber_callback(const OccupancyGrid::SharedPtr map);

};
}
#endif