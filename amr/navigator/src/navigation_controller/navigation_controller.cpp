/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <utility>
#include "path_planner/path_publisher.hpp"

#include "navigation_controller/navigation_controller.hpp"

namespace navigator
{

NavigationController::NavigationController()
: Node("NavigationController"),
  local_conf_path_(declare_parameter<std::string>(
    "local_costmap_conf",
    "/home/penwang/Code/ros/navigator/navigator/config/local_costmap.yaml")),
  global_conf_path_(declare_parameter<std::string>(
    "global_costmap_conf",
    "/home/penwang/Code/ros/navigator/navigator/config/global_costmap.yaml"))
{
  std::unique_lock<std::mutex> lk(request_mutex_);
  init_nodes();
}

NavigationController::~NavigationController()
{
}

void NavigationController::init_nodes()
{
  RCLCPP_INFO(this->get_logger(), "init_nodes");
  //TODO: fix the conditon, it is wrong
  if (local_conf_path_ == "" || global_conf_path_ == "") {
    RCLCPP_INFO(this->get_logger(), "init_nodes failed because of no set the conf path");
    return;
  }

  executor_ = std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>(
    new rclcpp::executors::MultiThreadedExecutor());

  algorithm_ = std::shared_ptr<NavPlanner>(
    new NavPlanner());

  manager_ = std::shared_ptr<VirtualPathManager>(
    new VirtualPathManager());

  rclcpp::NodeOptions option;

  twist_client_ = std::shared_ptr<ReducedTwistServiceClient>(
    new ReducedTwistServiceClient(option));

  virtual_path_service_server_ = std::shared_ptr<VirtualPathServiceServer>(
    new VirtualPathServiceServer(manager_));

  odom_sub_ = std::shared_ptr<OdomSubscriber>(
    new OdomSubscriber(option));

  vel_publisher_ = std::shared_ptr<TwistPublisher>(
    new TwistPublisher(option));

  narrow_nav_ = std::shared_ptr<LaserFeatureROS>(
    new LaserFeatureROS(vel_publisher_));

  robot_ctrl_ = std::shared_ptr<PidController>(
    new PidController());

  path_publisher_ = std::shared_ptr<PathPublisher>(
    new PathPublisher());

  local_cost_map_generator_ = std::shared_ptr<CostMap2DROS>(
    new CostMap2DROS(
      local_conf_path_,
      (std::string) "local_costmap"));

  global_cost_map_generator_ = std::shared_ptr<CostMap2DROS>(
    new CostMap2DROS(
      global_conf_path_,
      (std::string) "global_costmap"));

  mannual_marker_ = std::shared_ptr<MannualMarker>(
    new MannualMarker(
      path_publisher_,
      narrow_nav_));

  ps_service_server_ = std::shared_ptr<PositionModeServiceServer>(
    new PositionModeServiceServer(
      twist_client_));

  narrow_path_planner_ = std::shared_ptr<NarrowPathPlanner>(
    new NarrowPathPlanner(
      twist_client_,
      narrow_nav_));

  local_path_planner_ = std::shared_ptr<LocalPathPlanner>(
    new LocalPathPlanner(
      odom_sub_,
      vel_publisher_,
      path_publisher_,
      local_cost_map_generator_));

  global_path_planner_ = std::shared_ptr<GlobalPathPlanner>(
    new GlobalPathPlanner(
      narrow_path_planner_,
      local_path_planner_,
      mannual_marker_,
      algorithm_,
      global_cost_map_generator_,
      path_publisher_,
      ps_service_server_));

  follow_path_planner_ = std::shared_ptr<FollowPathPlanner>(
    new FollowPathPlanner(
      narrow_path_planner_,
      local_path_planner_,
      mannual_marker_,
      algorithm_,
      global_cost_map_generator_,
      path_publisher_,
      manager_,
      odom_sub_,
      robot_ctrl_,
      vel_publisher_));

  follow_path_server_ = std::shared_ptr<FollowPathActionServer>(
    new FollowPathActionServer(
      follow_path_planner_));

  navigation_server_ = std::shared_ptr<NavigationActionServer>(
    new NavigationActionServer(
      global_path_planner_));

  tf_subscriber_ = std::shared_ptr<TFSubscriber>(
    new TFSubscriber(
      follow_path_server_,
      navigation_server_));

  ms_service_server_ = std::shared_ptr<MarkingSystemServiceServer>(
    new MarkingSystemServiceServer(
      tf_subscriber_,
      mannual_marker_));

  exception_subscriber_ = std::shared_ptr<ExceptionSubscriber>(
    new ExceptionSubscriber(
      global_path_planner_,
      follow_path_planner_));

  executor_->add_node(path_publisher_);
  executor_->add_node(ms_service_server_);
  executor_->add_node(ps_service_server_);
  executor_->add_node(tf_subscriber_);
  executor_->add_node(follow_path_server_);
  executor_->add_node(navigation_server_);
  executor_->add_node(exception_subscriber_);
  executor_->add_node(twist_client_);
  executor_->add_node(odom_sub_);
  executor_->add_node(vel_publisher_);
  executor_->add_node(local_cost_map_generator_);
  executor_->add_node(global_cost_map_generator_);
  executor_->add_node(narrow_nav_);
  executor_->add_node(virtual_path_service_server_);
}
}
