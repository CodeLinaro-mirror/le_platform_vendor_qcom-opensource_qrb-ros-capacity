/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/narrow_path_planner.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include "common/common.hpp"
#include "navigator_interfaces/srv/reduced_twist.hpp"
#include "path_planner/reduced_twist_service_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace navigator;

class Demo : public rclcpp::Node
{
public:
  explicit Demo(NarrowPathPlanner& narrow_path) : Node("demo1")
  {
    narrow_path_ = &narrow_path;
    point_2d start_point;
    start_point.x = 0;
    start_point.y = 0;
    start_point.angle = 2;
    narrow_path.set_current_type(NarrowPathPlanner::TYPE_ODOM);
    narrow_path.update_current_point(start_point);
    std::thread t1([this, &narrow_path] {
      point_2d start_point;
      point_2d end_point;
      start_point.x = 1;
      start_point.y = 1;
      start_point.angle = 10;
      end_point.x = 10;
      end_point.y = 10;
      end_point.angle = 10;
      narrow_path.start_narrow_path_navigation(start_point, end_point);
      RCLCPP_INFO(this->get_logger(), "start_navigation");
    });
    t1.detach();

    auto callback = [this](std_msgs::msg::Float32::ConstSharedPtr msg) -> void {
      point_2d start_point;
      start_point.x = msg->data;
      start_point.y = msg->data;
      start_point.angle = 10;
      narrow_path_->update_current_point(start_point);
    };
    /** for TF case**/
    sub_ = create_subscription<std_msgs::msg::Float32>("test", 10, callback);
    auto client_callback =
        [this](const std::shared_ptr<rmw_request_id_t> request_header,
               const std::shared_ptr<navigator_interfaces::srv::ReducedTwist::Request> request,
               std::shared_ptr<navigator_interfaces::srv::ReducedTwist::Response> response) {
          int type = request->request_type;
          RCLCPP_INFO(this->get_logger(), "Incoming request type: %d", type);
          if (type == 0) {
            RCLCPP_INFO(this->get_logger(), "change_mode: %d", request->change_mode);
          } else if (type == 1) {
            RCLCPP_INFO(this->get_logger(), "rotation_angle: %f", request->rotation_angle);
          } else if (type == 2) {
            RCLCPP_INFO(this->get_logger(), "rotation_angle: %f", request->forward_mileage);
          }
          response->result = true;
          std::this_thread::sleep_for(std::chrono::seconds(2));
          return;
        };
    srv_ = create_service<navigator_interfaces::srv::ReducedTwist>("reduce_twist", client_callback);
  }

private:
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;
  rclcpp::Service<navigator_interfaces::srv::ReducedTwist>::SharedPtr srv_;
  NarrowPathPlanner* narrow_path_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  auto executor = std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>(
      new rclcpp::executors::MultiThreadedExecutor());
  auto node = std::make_shared<ReducedTwistServiceClient>();

  NarrowPathPlanner narrow_path(node);
  auto demo = std::make_shared<Demo>(narrow_path);

  executor->add_node(node);
  executor->add_node(demo);
  executor->spin();
  rclcpp::shutdown();
  return 0;
}
