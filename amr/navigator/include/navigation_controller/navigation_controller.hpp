/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_CONTROLLER_HPP_
#define NAVIGATION_CONTROLLER_HPP_

#include <string.h>

#include <mutex>

#include "navigation_controller/exception_subscriber.hpp"
#include "navigation_controller/follow_path_action_server.hpp"
#include "navigation_controller/virtual_path_service_server.hpp"
#include "navigation_controller/marking_system_service_server.hpp"
#include "navigation_controller/navigation_action_server.hpp"
#include "navigation_controller/tf_subscriber.hpp"
#include "path_planner/odom_subscriber.hpp"
#include "navigation_algorithm/nav_planner.hpp"
#include "narrow_controller/laser_feature_ros.h"
#include "narrow_controller/pid_controller.hpp"

namespace navigator
{
/**
 * @class navigation_controller::NavigationController
 * @desc The NavigationController create nodes to control the Navigation.
 */
class NavigationController : public rclcpp::Node
{
public:
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;

  /**
   * @desc A constructor for NavigationController
   */
  NavigationController();

  /**
   * @desc A destructor for NavigationController
   */
  ~NavigationController();

private:
  void init_nodes();

  std::mutex request_mutex_;

  std::string local_conf_path_ = "navigator/src/data/local_costmap.yaml";
  std::string global_conf_path_ = "navigator/src/data/global_costmap.yaml";

  std::shared_ptr<MarkingSystemServiceServer> ms_service_server_;
  std::shared_ptr<PositionModeServiceServer> ps_service_server_;
  std::shared_ptr<TFSubscriber> tf_subscriber_;
  std::shared_ptr<FollowPathActionServer> follow_path_server_;
  std::shared_ptr<NavigationActionServer> navigation_server_;
  std::shared_ptr<ExceptionSubscriber> exception_subscriber_;

  std::shared_ptr<MannualMarker> mannual_marker_;
  std::shared_ptr<FollowPathPlanner> follow_path_planner_;
  std::shared_ptr<GlobalPathPlanner> global_path_planner_;
  std::shared_ptr<NarrowPathPlanner> narrow_path_planner_;
  std::shared_ptr<LocalPathPlanner> local_path_planner_;
  std::shared_ptr<NavPlanner> algorithm_;
  std::shared_ptr<CostMap2DROS> local_cost_map_generator_;
  std::shared_ptr<CostMap2DROS> global_cost_map_generator_;
  std::shared_ptr<ReducedTwistServiceClient> twist_client_;
  std::shared_ptr<OdomSubscriber> odom_sub_;
  std::shared_ptr<TwistPublisher> vel_publisher_;
  std::shared_ptr<PathPublisher> path_publisher_;
  std::shared_ptr<LaserFeatureROS> narrow_nav_;
  std::shared_ptr<PidController> robot_ctrl_;
  std::shared_ptr<VirtualPathManager> manager_;
  std::shared_ptr<VirtualPathServiceServer> virtual_path_service_server_;
};
}  // namespace navigator
#endif  // NAVIGATION_CONTROLLER_HPP_