/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/follow_path_planner.hpp"

#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
//TODO: FollowPathPlanner need be rebuilded refer to the new solution

namespace navigator
{
FollowPathPlanner::FollowPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                                     std::shared_ptr<LocalPathPlanner>& local_path_planner,
                                     std::shared_ptr<MannualMarker>& manual_marker,
                                     std::shared_ptr<NavPlanner>& algorithm,
                                     std::shared_ptr<CostMap2DROS>& cost_map_generator,
                                     std::shared_ptr<PathPublisher>& pub,
                                     std::shared_ptr<FollowPathManager>& manager,
                                     std::shared_ptr<OdomSubscriber>& odom_sub,
                                     std::shared_ptr<RobotCtrl>& robot_ctrl,
                                     std::shared_ptr<TwistPublisher>& vel_publisher)
  : PathPlanner((char*)"follow_path",
                narrow_path_planner,
                local_path_planner,
                manual_marker,
                algorithm,
                pub,
                cost_map_generator)
{
  thread_name_ = (char*)"follow_path";
  manager_ = manager;
  odom_sub_ = odom_sub;
  robot_ctrl_ = robot_ctrl;
  vel_publisher_ = vel_publisher;
  is_doing_path_planner = false;
  msg_queue_working_ = true;
  narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
  thread_handle_msg_ =
      std::make_shared<std::thread>(std::mem_fn(&FollowPathPlanner::handle_msg), this);
}

FollowPathPlanner::~FollowPathPlanner()
{
  msg_queue_working_ = false;
  queue_.notify();
  if (thread_handle_msg_->joinable()) {
    thread_handle_msg_->join();
  }
  request_stop_navigation();
  notify_current_path_navigation_complete(true);
}

void FollowPathPlanner::request_stop_navigation()
{
  RCLCPP_INFO(logger_, "Request stop navigation");
  is_doing_path_planner = false;
  stop_navigation();
  stop_publish_real_path();
  destroy_path_planner_thread();
  destroy_timer();
}

uint64_t FollowPathPlanner::request_follow_path(Path path, int type)
{
  if (is_doing_path_planner) {
    RCLCPP_INFO(logger_, "There is a path is in executed state.");
    return 0;
  }

  int point_size;
  point_list_.clear();
  get_point_array(path, point_list_, point_size);
  //check the amr position whether is the scope of start point
  if (point_list_.size() == 0) {
    RCLCPP_WARN(logger_, "There is no path.");
    return 0;
  }
  point_2d start_point = point_list_.at(0);
  point_2d current_point;
  get_current_point(current_point);
  double distance = point_distance(current_point, start_point);
  RCLCPP_INFO(logger_, "-----Current position is %.3f", distance);
  if (distance > 0.5) {
    RCLCPP_INFO(logger_,
        "Current position(%.3f,%.3f,%.3f) is %f meter away from the start point(%.3f,%.3f,%.3f)",
        current_point.x, current_point.y, current_point.angle, distance,
        start_point.x, start_point.y, start_point.angle);
    return 0;
  }

  // update current navigation id
  current_navigation_msg_id_ = create_message_id();

  publish_follow_path(point_list_);
  final_point_ = point_list_.at(point_size - 1);
  is_doing_path_planner = true;
  if (type == TYPE_EVEN_POINT_PATH) {
    follow_path_type_ = TYPE_EVEN_POINT_PATH;
    execute_path_list_.clear();
    path_classification(point_list_, execute_path_list_);
    RCLCPP_INFO(logger_, "path classification finished!");
    RCLCPP_INFO(logger_, "path list size: %d", execute_path_list_.size());
    if (execute_path_list_.size() == 1) {
      start_path_navigation_without_narrow_area(execute_path_list_);
    } else {
      start_path_navigation_include_narrow_area(execute_path_list_);
    }
  } else if (type == TYPE_KEY_POINT_PATH) {
    follow_path_type_ = TYPE_KEY_POINT_PATH;
    start_path_navigation_without_p2p();
  }
  return current_navigation_msg_id_;
}

void FollowPathPlanner::register_navigation_callback(navigation_completed_func_t cb)
{
  RCLCPP_INFO(logger_, "register_navigation_callback");
  navigation_cb_.push_back(cb);
}

void FollowPathPlanner::notify_current_path_navigation_complete(bool is_arrive_target)
{
  for (auto it : navigation_cb_) {
    it(current_navigation_msg_id_, is_arrive_target);
  }
}

void FollowPathPlanner::start_path_navigation_without_p2p()
{
  navigation_by_follow_path();
}

void FollowPathPlanner::handle_amr_exception(bool exception)
{
  if (!exception) {
    return;
  }
  request_stop_navigation();
  notify_current_path_navigation_complete(false);
}

bool FollowPathPlanner::arrive_final_target_point_scope(point_2d& current_point,
                                                        point_2d& final_point)
{
  if (!is_doing_path_planner) {
    return false;
  }

  publish_real_path(current_point);

  int index;
  uint32_t path_size = execute_path_list_.size();
  if (path_size == 0) {
    return false;
  }
  double distance = point_distance(current_point, final_point);
  if (distance < 2) {
    RCLCPP_INFO(logger_, "Current position is still %f meter away from the target", distance);
  }
  bool result = distance < POSITION_TOLERANCE;
  if (result) {
    RCLCPP_INFO(logger_, "path list size is %d when arriving fianl target", path_size);
    if (path_size == 1) {
      RCLCPP_INFO(logger_, "Finish follow path navigation!");
      request_stop_navigation();
      notify_current_path_navigation_complete(true);
      return true;
    }
  }
  if (path_size > 1) {
    std::vector<point_2d> current_execute;
    get_current_executing_path(current_execute);
    RCLCPP_INFO(logger_,
              "current execute path end point x: %f, y: %f",
              current_execute.at(current_execute.size() - 1).x,
              current_execute.at(current_execute.size() - 1).y);
    bool result_end_point = arrive_path_end_point(current_point, current_execute);
    if (result_end_point) {
      RCLCPP_INFO(logger_, "segement path execute finished!");
      return false;
    }
  }

  std::vector<point_2d> executing_path;
  if (path_execute_index_ >= 0) {
    executing_path = execute_path_list_.at(path_execute_index_);
  } else {
    executing_path = execute_path_list_.at(0);
  }
  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_DEMAND) &&
      is_out_of_path_range(current_point, executing_path, index)) {
    if (!is_demand_to_update()) {
      return false;
    }
    ondemand_update(executing_path, index);
  }
  return false;
}

void FollowPathPlanner::ondemand_update(std::vector<point_2d> executing_path, int index)
{
  RCLCPP_INFO(logger_,
              "ondemand update invoke!");
  acquire_ondemand_lock();
  local_path_planner_->pause_move();
  point_2d correction_path_end_point;
  auto size = executing_path.size();
  correction_path_end_point = executing_path.at(index);
  std::vector<point_2d> correction_point_list =
      get_navigation_global_path(current_point_, correction_path_end_point);
  for (std::size_t i = index + 1; i < size; i++) {
    correction_point_list.push_back(executing_path.at(i));
  }
  local_path_planner_->start_p2p_path_navigation(correction_point_list);
  last_demand_update_time_ = rclcpp::Clock().now().seconds();
  release_ondemand_lock();
}

void FollowPathPlanner::timer_update()
{
  RCLCPP_INFO(logger_, "timer update invoke!");
  if (!is_doing_path_planner) {
    return;
  }
  int index;
  point_2d current_point;
  std::vector<point_2d> current_execute;
  get_current_point(current_point);
  get_current_executing_path(current_execute);
  bool arrive_end_point = arrive_path_end_point(current_point, current_execute);
  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_TIMER) && !arrive_end_point &&
      is_out_of_path_range(current_point, current_execute, index)) {
    acquire_ondemand_lock();
    point_2d correction_path_end_point;
    if (path_execute_index_ >= 0) {
      correction_path_end_point = current_execute.at(index);
    } else {  // follow path without narrow path case
      get_final_point(correction_path_end_point);
    }
    std::vector<point_2d> correction_path =
        get_navigation_global_path(current_point, correction_path_end_point);
    auto size = current_execute.size();
    for (std::size_t i = index + 1; i < size; i++) {
      correction_path.push_back(current_execute.at(i));
    }
    local_path_planner_->start_p2p_path_navigation(correction_path);
    release_ondemand_lock();
  }
}

bool FollowPathPlanner::start_path_navigation_without_narrow_area(
    std::vector<std::vector<point_2d>>& path_list)
{
  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    set_timer(duration);
  }
  path_execute_index_ = -1;
  executing_path_is_p2p_ = true;
  narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
  local_path_planner_->start_p2p_path_navigation(path_list.at(0));
  return true;
}

void FollowPathPlanner::get_point_array(Path path, std::vector<point_2d>& points, int& point_size)
{
  point_size = 0;
  point_2d point;
  for (auto pose : path.poses) {
    convert_pose_to_2d_point(pose, point);
    points.push_back(point);
    point_size++;
  }

  //Get the follow path from the waypoints if user only provides the end point
  if (point_size == 1) {
    point_2d current_point;
    get_current_point(current_point);
    point_2d end = points[0];
    manager_->get_follow_path(current_point, end, sub_path_list_);

    points.clear();
    RCLCPP_INFO(logger_, "sub_path_list size=%d", sub_path_list_.size());
    for(auto sub_info : sub_path_list_) {
      std::vector<point_2d> sub_points = sub_info.path;
      points.insert(points.end(), sub_points.begin(), sub_points.end());
    }
    point_size = points.size();
    RCLCPP_INFO(logger_, "Get follow path(size=%d) from the waypoints", point_size);
  } else {
    //Get the follow path from the user, nothing to do
    RCLCPP_INFO(logger_, "Get follow path(size=%d)", point_size);
  }
}

void FollowPathPlanner::start_path_navigation_include_narrow_area(
     std::vector<std::vector<point_2d>>& path_list)
{
  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    set_timer(duration);
  }
  create_path_planner_thread(path_list);
}

void FollowPathPlanner::create_path_planner_thread(
    const std::vector<std::vector<point_2d>>& path_list)
{
  path_execute_index_ = -1;
  thread_running_ = true;
  auto fun = [this]() -> void {
    for (auto point_list : execute_path_list_) {
      if (!thread_running_) {
        RCLCPP_INFO(logger_, "path thread exit");
        break;
      }
      RCLCPP_INFO(logger_, "execute path planner index: %d", path_execute_index_);
      path_execute_index_++;
      execute_segement_navigation(point_list, executing_path_is_p2p_, executing_path_is_narrow_);
      wait_for_current_path_navigation_finished();
    }
  };
  thread_path_navigation_ = std::make_shared<std::thread>(fun);
  pthread_setname_np(thread_path_navigation_->native_handle(), thread_name_);
}

void FollowPathPlanner::get_current_executing_path(std::vector<point_2d>& path)
{
  if (path_execute_index_ < 0) {
    path = execute_path_list_.at(0);
  } else {
    path = execute_path_list_.at(path_execute_index_);
  }
}

void FollowPathPlanner::finish_narrow_navigation()
{
    // stop current segement navigation
    stop_navigation();
    notify_current_path_navigation_completed();
}

void FollowPathPlanner::navigation_by_follow_path()
{
  uint32_t len = sub_path_list_.size();
  for(uint32_t i = 0; i < len; i++) {
    send_msg(i, len);
  }
}

void FollowPathPlanner::navigation_by_sub_path()
{
  while(true) {
    point_2d current_point;
    get_current_point(current_point);
    Eigen::Vector3f robot_velocity;
    get_robot_velocity(robot_velocity);

    RCLCPP_DEBUG(logger_, "vel(%.2f,%.2f,%.2f), position(%.2f,%.2f,%.2f)",
                robot_velocity[0], robot_velocity[1], robot_velocity[2],
                current_point.x, current_point.y, current_point.angle);

    Eigen::Vector3d p;
    Eigen::Vector2d vel;
    p[0] = current_point.x;
    p[1] = current_point.y;
    p[2] = current_point.angle;
    vel[0] = robot_velocity[0];
    vel[1] = robot_velocity[2];
    robot_ctrl_->updateState(p, vel);

    double v_x = 0;
    double v_z = 0;
    robot_ctrl_->ctrlExecution(v_x, v_z);
    if (robot_ctrl_->isPathFinished()) {
      robot_ctrl_->resetControllerFlag();
      //execute next sub path
      RCLCPP_INFO(logger_, "-------END SUB PATH NAVIGATION--------");
      publish_twist(0, 0, 0);
      return;
    }
    publish_twist(v_x, 0, v_z);
    usleep(100 * 1000);//100ms
  }
}

void FollowPathPlanner::get_robot_velocity(Eigen::Vector3f& robot_vel)
{
  nav_2d_msgs::msg::Twist2D twist;
  odom_sub_->get_robot_velocity(twist);
  robot_vel[0] = twist.x;
  robot_vel[1] = twist.y;
  robot_vel[2] = twist.theta;
}

void FollowPathPlanner::handle_msg()
{
  NavigationMsg msg;

  while (msg_queue_working_) {
    queue_.wait(msg);
    if (msg.type != (int)NavigationMsg::NAVIGATION_BY_SUB_PATH) {
      RCLCPP_ERROR(logger_, "Msg is invalid");
      continue;
    }
    uint32_t sub_path_id = msg.id;
    uint32_t len = sub_path_list_.size();
    if ((len == 0) || (sub_path_id >= len)) {
      RCLCPP_ERROR(logger_, "Sub path is invalid, len=%d, sub_path_id=%d", len, sub_path_id);
      return;
    }

    std::vector<Eigen::Vector2d> path;
    sub_path_info sub_info = sub_path_list_[sub_path_id];
    std::vector<point_2d> sub_path = sub_info.path;
    uint32_t point_len = sub_path.size();
    for(uint32_t i = 0; i < point_len; i++) {
      Eigen::Vector2d p;
      p[0] = sub_path[i].x;
      p[1] = sub_path[i].y;
      path.push_back(p);
    }
    RCLCPP_INFO(logger_,
      "=START SUB PATH NAVIGATION(sub_id=%d,len=%d)FROM(%.2f,%.2f,%.2f) TO(%.2f,%.2f,%.2f)=",
          sub_path_id, point_len,
          sub_path[0].x, sub_path[0].y, sub_path[0].angle,
          sub_path[point_len - 1].x, sub_path[point_len - 1].y, sub_path[point_len - 1].angle);
    robot_ctrl_->addNarrowPath(path);
    navigation_by_sub_path();
    if (sub_path_id == (len - 1)) {
      request_stop_navigation();
      notify_current_path_navigation_complete(true);
    }
  }
}

void FollowPathPlanner::send_msg(uint32_t id, uint32_t count)
{
  NavigationMsg msg;
  msg.type = (int)NavigationMsg::NAVIGATION_BY_SUB_PATH;
  msg.id = id;
  msg.count = count;
  queue_.push(msg);
}

void FollowPathPlanner::publish_twist(double vx, double vy, double vangle)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = vx;
  twist.linear.y = vy;
  twist.angular.z = vangle;
  RCLCPP_DEBUG(logger_, "=Publish velocity_x:%f,velocity_y:%f,velocity_theta:%f",
               twist.linear.x,
               twist.linear.y,
               twist.angular.z);

  vel_publisher_->send_velocity(twist);
}

void FollowPathPlanner::stop_publish_real_path()
{
  real_path_.clear();
}

void FollowPathPlanner::publish_real_path(point_2d& point)
{
  RCLCPP_INFO(logger_, "publish_real_path, size=%d,nav=%d",
      real_path_.size(), is_doing_path_planner);
  if (!is_doing_path_planner) {
    return;
  }

  point_2d p;
  p.x = point.x ;
  p.y = point.y;
  real_path_.push_back(p);
  pub_->publish_real_path(real_path_);
}

uint64_t FollowPathPlanner::create_message_id()
{
  // create new message id
  std::unique_lock<std::mutex> lk(msg_mutex_);
  if (msg_id_ == UINT64_MAX) {
    msg_id_ = 0;
  }

  int id = ++msg_id_;
  lk.unlock();
  return id;
}
}  // namespace navigator
