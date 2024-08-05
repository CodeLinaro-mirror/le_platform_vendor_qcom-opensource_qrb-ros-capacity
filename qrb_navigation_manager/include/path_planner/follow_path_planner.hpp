/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_FOLLOW_PATH_PLANNER
#define NAVIGATION_MANAGER_FOLLOW_PATH_PLANNER

#include <condition_variable>
#include <mutex>
#include <thread>

#include "common/common.hpp"
#include "local_path_planner.hpp"
#include "virtual_path_manager.hpp"
#include "narrow_path_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "path_planner.hpp"
#include "global_path_planner.hpp"
#include "pid_controller.hpp"
#include "dwa_util.hpp"

using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;

namespace qrb
{
namespace navigation_manager
{

struct coordinate
{
  uint32_t x;
  uint32_t y;
};

class FollowPathPlanner : public PathPlanner
{
protected:
  void timer_update() override;

  void ondemand_update(std::vector<point_2d> executing_path, int index) override;
  bool start_path_navigation_without_narrow_area(
    std::vector<std::vector<point_2d>>& path_list) override;

  void create_path_planner_thread(
    const std::vector<std::vector<point_2d>>& path_list) override;
  void get_current_executing_path(std::vector<point_2d>& path);
  void start_path_navigation_include_narrow_area(
    std::vector<std::vector<point_2d>>& path_list) override;
  void finish_narrow_navigation() override;

private:
  void start_path_navigation_without_p2p();
  uint8_t get_point_array(Path path,
                          std::vector<point_2d>& points,
                          uint32_t& point_size);
  uint8_t get_path_by_waypoint(uint32_t goal_id,
                               vector<uint32_t>& passing_ids,
                               vector<point_2d>& path,
                               uint32_t& point_size);
  void get_path_start_2_goal(point_2d& start,
                                 point_2d& goal,
                                 vector<point_2d>& path,
                                 vector<sub_path_info>& sub_path);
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

  bool confirm_sub_path_invalid(std::vector<point_2d>& path);
  void remove_all_msg();
  void update_follow_path();
  bool confirm_path_invalid(point_2d& start, point_2d& end);
  void get_local_costmap(nav_msgs::msg::OccupancyGrid& map);
  void convert_costmap_to_binary_map(nav_msgs::msg::OccupancyGrid& map,
                                     std::shared_ptr<BinaryCostMap> costmap);
  uint8_t binarization(const int8_t value);
  bool is_same_coordinate(coordinate& c1, coordinate& c2);
  void convert_world_map_path_to_cost_map_path(std::vector<point_2d>& path,
                                               std::vector<point_2d>& local_path);
  void convert_2d_point_from_world_map_to_cost_map(point_2d& point,
                                                   double origin_x,
                                                   double origin_y);
  void get_local_path(point_2d current_point,
                      std::vector<point_2d>& local_cost_map_path,
                      std::shared_ptr<BinaryCostMap> local_cost_map,
                      std::vector<point_2d>& local_path);
  bool out_of_local_window(local_window window, double px, double py);

  uint32_t follow_path_type_;

  bool executing_path_is_p2p_;
  bool executing_path_is_narrow_;
  bool msg_queue_working_;
  MessageQueue queue_;
  std::shared_ptr<std::thread> thread_handle_msg_;
  char* thread_name_;
  std::vector<point_2d> point_list_;
  std::vector<sub_path_info> sub_path_list_;
  //std::shared_ptr<OdomSubscriber> odom_sub_;
  std::shared_ptr<PidController> robot_ctrl_;
  //std::shared_ptr<TwistPublisher> vel_publisher_;
  std::shared_ptr<VirtualPathManager> manager_;
  std::vector<point_2d> real_path_;
  std::vector<navigation_completed_func_t> navigation_cb_;
  uint64_t current_navigation_msg_id_ = 0;
  std::mutex msg_mutex_;
  uint64_t msg_id_ = 0;
  uint32_t goal_id_;
  vector<uint32_t> passing_ids_;
  Path current_path_;
  std::shared_ptr<BinaryCostMap> binary_costmap_;
  std::shared_ptr<CostMap2DROS> cost_map_generator_;

  rclcpp::Logger logger_{ rclcpp::get_logger("follow_path_planner") };

public:
  bool compute_follow_path(uint32_t goal, nav_msgs::msg::Path& path);
  bool compute_follow_path(uint32_t goal,
       vector<uint32_t>& passing_ids, nav_msgs::msg::Path& path);
  void handle_amr_exception(bool exception) override;
  bool arrive_final_target_point_scope(point_2d& current_point, point_2d& final_point) override;
  uint64_t request_follow_path(Path path);
  uint64_t request_follow_path(uint32_t goal, vector<uint32_t>& passing_ids);
  void request_stop_navigation();
  void register_navigation_callback(navigation_completed_func_t cb);

  FollowPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                    std::shared_ptr<LocalPathPlanner>& local_path_planner,
                    std::shared_ptr<MannualMarker>& manual_marker,
                    std::shared_ptr<NavPlanner>& algorithm,
                    std::shared_ptr<CostMap2DROS>& cost_map_generator,
                    std::shared_ptr<VirtualPathManager>& manager,
                    std::shared_ptr<PidController>& robot_ctrl
                    );

  const static uint8_t TYPE_INVALID_PATH = 0;
  const static uint8_t TYPE_EVEN_POINT_PATH = 1;
  const static uint8_t TYPE_WAYPOINT_PATH = 2;
  ~FollowPathPlanner();
};
}  // namespace navigation_manager
}  // namespace qrb

#endif
