/*
 * Copyright (c) 2023-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include"nav_2d_msgs/msg/twist2_d_stamped.hpp"
#include"nav_2d_msgs/msg/twist2_d.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "arm_interfaces/srv/arm_cmd.hpp"
#include <cstdlib>
using namespace std::chrono_literals;
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);



  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("final_navi_client_node");
  rclcpp::Client<arm_interfaces::srv::ArmCmd>::SharedPtr client =
    node->create_client<arm_interfaces::srv::ArmCmd>("station_id");

  auto request = std::make_shared<arm_interfaces::srv::ArmCmd::Request>();
  request->command_type=std::atoi(argv[1]);
  request->station_id=std::atoi(argv[2]);  
  
  while (!client->wait_for_service(100s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service. Exiting.");
      return 0;
    }
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
  }

  auto result = client->async_send_request(request);
  // Wait for the result.
  if (rclcpp::spin_until_future_complete(node, result) ==
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "result: %d", result.get()->result);
    if(request->command_type == 2){
      std::cout<<"id size :"<<result.get()->ids.size()<<"\n include: ";
      for(int i=0;i<result.get()->ids.size();++i){
        std::cout<<int(result.get()->ids[i])<<" ";
      }
      std::cout<<"\n";
    }
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call service pose compensator");
  }
  
  rclcpp::shutdown();
  return 0;
}