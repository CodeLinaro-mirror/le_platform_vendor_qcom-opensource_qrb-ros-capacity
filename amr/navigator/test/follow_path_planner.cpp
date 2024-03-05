/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/follow_path_planner.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include "common/common.hpp"
#include "navigator_interfaces/srv/reduced_twist.hpp"
#include "path_planner/narrow_path_planner.hpp"
#include "path_planner/reduced_twist_service_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "navigation_algorithm/nav_planner.hpp"

using namespace navigator;

class Demo : public rclcpp::Node
{
public:
  explicit Demo(std::shared_ptr<FollowPathPlanner>& follow_path_planner) : Node("demo")
  {
    follow_path_planner_ = follow_path_planner;
    //follow_path_planner_->set_update_type(PathPlanner::UPDATE_TYPE_DEMAND);
    follow_path_planner_->set_update_type(PathPlanner::UPDATE_TYPE_TIMER);
    auto callback = [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) -> void {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose = msg->pose;
      pose.header = msg->header;
      follow_path_planner_->update_current_pose(pose);
    };
    /** for TF case**/
    sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("update_test", 10, callback);

    auto stop_callback = [this](std_msgs::msg::Float32::ConstSharedPtr msg) -> void {
      nav_msgs::msg::Path path;
      if (msg->data >= 1 && msg->data < 2) {
        RCLCPP_INFO(this->get_logger(), "stop navigation");
        follow_path_planner_->request_stop_navigation();
      } else if (msg->data >= 2 && msg->data < 3) {
        RCLCPP_INFO(this->get_logger(), "handle amr exception");
        follow_path_planner_->handle_amr_exception(true);
      } else if (msg->data >= 3 && msg->data < 4) {
        RCLCPP_INFO(this->get_logger(), "request follow path include narrow");
        path = create_path_include_narrow();
        follow_path_planner_->request_follow_path(path);
      } else if (msg->data >= 4 && msg->data < 5) {
        RCLCPP_INFO(this->get_logger(), "request follow path without narrow");
        path = create_path_exclude_narrow();
        follow_path_planner_->request_follow_path(path);
      }
    };
    stop_sub_ = create_subscription<std_msgs::msg::Float32>("test", 10, stop_callback);
  }

  nav_msgs::msg::Path create_path_include_narrow()
  {
    nav_msgs::msg::Path path;
    geometry_msgs::msg::PoseStamped pose;
    for (int i = 1 ; i < 20; i++) {
      pose.pose.position.x = i;
      pose.pose.position.y = i;
      path.poses.push_back(pose);
    }
    return path;
  }

  nav_msgs::msg::Path create_path_exclude_narrow()
  {
    nav_msgs::msg::Path path;
    geometry_msgs::msg::PoseStamped pose;
    for (int i = 16 ; i < 30; i++) {
      pose.pose.position.x = i;
      pose.pose.position.y = i;
      path.poses.push_back(pose);
    }
    return path;
  }

private:
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr stop_sub_;
  std::shared_ptr<FollowPathPlanner> follow_path_planner_;
};

class Demo2 : public rclcpp::Node
{
public:
  explicit Demo2() : Node("demo2")
  {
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
  rclcpp::Service<navigator_interfaces::srv::ReducedTwist>::SharedPtr srv_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto executor = std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>(
      new rclcpp::executors::MultiThreadedExecutor());
  auto rtwist_client_ = std::make_shared<ReducedTwistServiceClient>();

  auto odom_sub = std::shared_ptr<OdomSubscriber>(new OdomSubscriber());
  auto twist_pub = std::shared_ptr<TwistPublisher>(new TwistPublisher());
  auto manager = std::shared_ptr<VirtualPathManager>(new VirtualPathManager());

  auto narrow_path = std::shared_ptr<NarrowPathPlanner>(new NarrowPathPlanner(rtwist_client_));
  std::shared_ptr<LocalPathPlanner> local_path;
  auto nav_planner = std::shared_ptr<NavPlanner>(new NavPlanner());

  auto pub = std::shared_ptr<PathPublisher>(new PathPublisher());

  auto robot_ctrl = std::shared_ptr<PidController>(new PidController());

  auto mannual_marker = std::shared_ptr<MannualMarker>(new MannualMarker(pub));
  uint8_t id =mannual_marker->add_marked_narrow_area({ 10, 10, 15, 10, 10, 15, 15, 15 });
  point_2d point;
  point.x = 11;
  point.y = 11;
  uint8_t ret = mannual_marker->is_point_in_narrow_area(point);
  RCLCPP_INFO(rclcpp::get_logger("debug"), "id: %d, ret: %d", id, ret);
  bool success = mannual_marker->add_marked_point(id, { 11, 11, 0 }, { 14, 14, 0 });
  RCLCPP_INFO(rclcpp::get_logger("debug"), "suceess: %d", success);
  std::vector<point_2d> point_list = mannual_marker->get_marked_point_list(ret);
  RCLCPP_INFO(rclcpp::get_logger("debug"), "point_list size: %d", point_list.size());

  std::shared_ptr<CostMap2DROS> global_cost_map_generator;


  auto follow_path_planner = std::shared_ptr<FollowPathPlanner>(
      new FollowPathPlanner(narrow_path,
                            local_path,
                            mannual_marker,
                            nav_planner,
                            global_cost_map_generator,
                            pub,
                            manager,
                            odom_sub,
                            robot_ctrl,
                            twist_pub));

  auto demo = std::make_shared<Demo>(follow_path_planner);
  auto demo2 = std::make_shared<Demo2>();

  executor->add_node(pub);
  executor->add_node(rtwist_client_);
  executor->add_node(demo);
  executor->add_node(demo2);
  executor->spin();
  rclcpp::shutdown();
  return 0;
}