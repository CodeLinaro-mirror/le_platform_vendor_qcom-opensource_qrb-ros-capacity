/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_FOLLOW_PATH_PLANNER
#define NAVIGATOR_FOLLOW_PATH_PLANNER

#include <condition_variable>
#include <mutex>
#include <thread>

#include "common/common.hpp"
#include "local_path_planner.hpp"
#include "follow_path_manager.hpp"
#include "narrow_path_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "path_planner.hpp"
#include "global_path_planner.hpp"
#include "robot_controller.h"

using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;

namespace navigator
{
class FollowPathPlanner : public PathPlanner
{
protected:
  void timer_update() override;

  void ondemand_update(std::vector<point_2d> executing_path, int index) override;
  bool
  start_path_navigation_without_narrow_area(std::vector<std::vector<point_2d>>& path_list) override;

  void create_path_planner_thread(const std::vector<std::vector<point_2d>>& path_list) override;
  void get_current_executing_path(std::vector<point_2d>& path);
  void start_path_navigation_include_narrow_area(
       std::vector<std::vector<point_2d>>& path_list) override;
  void finish_narrow_navigation() override;

private:
  void start_path_navigation_without_p2p();
  void get_point_array(Path path, std::vector<point_2d>& points, int& point_size);
  void navigation_by_follow_path();
  void navigation_by_sub_path();
  void get_robot_velocity(Eigen::Vector3f& robot_vel);
  void publish_twist(double vx, double vy, double vangle);
  void stop_publish_real_path();
  void publish_real_path(point_2d& point);
  void handle_msg();
  void send_msg(uint32_t id, uint32_t count);
  void notify_current_path_navigation_complete(bool is_arrive_target);
  uint64_t create_message_id();

  int follow_path_type_;

  bool executing_path_is_p2p_;
  bool executing_path_is_narrow_;
  bool msg_queue_working_;
  MessageQueue queue_;
  std::shared_ptr<std::thread> thread_handle_msg_;
  char* thread_name_;
  std::vector<point_2d> point_list_;
  std::vector<sub_path_info> sub_path_list_;
  std::shared_ptr<OdomSubscriber> odom_sub_;
  std::shared_ptr<RobotCtrl> robot_ctrl_;
  std::shared_ptr<TwistPublisher> vel_publisher_;
  std::shared_ptr<FollowPathManager> manager_;
  std::vector<point_2d> real_path_;
  std::vector<navigation_completed_func_t> navigation_cb_;
  uint64_t current_navigation_msg_id_ = 0;
  std::mutex msg_mutex_;
  uint64_t msg_id_ = 0;
  rclcpp::Logger logger_{ rclcpp::get_logger("follow_path_planner") };

public:
  void handle_amr_exception(bool exception) override;
  bool arrive_final_target_point_scope(point_2d& current_point, point_2d& final_point) override;
  uint64_t request_follow_path(Path path, int type);
  void request_stop_navigation();
  void register_navigation_callback(navigation_completed_func_t cb);

  FollowPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                    std::shared_ptr<LocalPathPlanner>& local_path_planner,
                    std::shared_ptr<MannualMarker>& manual_marker,
                    std::shared_ptr<NavPlanner>& algorithm,
                    std::shared_ptr<CostMap2DROS>& cost_map_generator,
                    std::shared_ptr<PathPublisher>& pub,
                    std::shared_ptr<FollowPathManager>& manager,
                    std::shared_ptr<OdomSubscriber>& odom_sub,
                    std::shared_ptr<RobotCtrl>& robot_ctrl,
                    std::shared_ptr<TwistPublisher>& vel_publisher);

  const static int TYPE_EVEN_POINT_PATH = 1;
  const static int TYPE_KEY_POINT_PATH = 2;
  ~FollowPathPlanner();
};
}  // namespace navigator

#endif
