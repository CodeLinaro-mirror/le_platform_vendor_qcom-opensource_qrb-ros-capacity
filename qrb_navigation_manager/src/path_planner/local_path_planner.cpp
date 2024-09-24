/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "local_path_planner.hpp"
#include "common/common.hpp"
#include "unistd.h"

#include <pthread.h>

namespace qrb {
namespace navigation_manager {

LocalPathPlanner::LocalPathPlanner(
    std::shared_ptr<CostMap2DROS> &cost_map_generator)
    : cost_map_generator_(cost_map_generator) {
  threshold_ = 100;
  current_point_.x = 0;
  current_point_.y = 0;
  current_point_.angle = 0;
}

LocalPathPlanner::~LocalPathPlanner() {}

void LocalPathPlanner::start_p2p_path_navigation(
    std::vector<nav_2d_path_t> &path) {
  p2p_path_by_angle_astar_ = path;
  current_path_type_ = (uint8_t)Navigation_Type::P2P_ANGLE_ASTAR;
  create_path_planner_thread();
}

void LocalPathPlanner::start_p2p_path_navigation(std::vector<point_2d> &path) {
  world_map_global_path_ = path;
  RCLCPP_INFO(logger_,
              "start_p2p_path_navigation, world_map_global_path size=%ld",
              world_map_global_path_.size());
  current_path_type_ = (uint8_t)Navigation_Type::P2P;
  create_path_planner_thread();
}

void LocalPathPlanner::stop_p2p_path_navigation() {
  destory_path_planner_thread();

  acquire_ondemand_lock();
  geometry_msgs::msg::Twist stop_twist;
  create_stop_twist_object(stop_twist);
  publish_twist(stop_twist);
  release_ondemand_lock();
}

void LocalPathPlanner::stop_moving()
{
  running_ = false;
  geometry_msgs::msg::Twist stop_twist;
  create_stop_twist_object(stop_twist);
  publish_twist(stop_twist);
}

void LocalPathPlanner::update_global_path(
    std::vector<nav_2d_path_t> &p2p_global_path) {
  acquire_timer_lock();
  set_global_path(p2p_global_path);
  release_timer_lock();
}

void LocalPathPlanner::register_publish_local_path_callback(
    publish_local_path_func_t cb) {
  RCLCPP_INFO(logger_, "register_publish_local_path_callback");
  publish_local_path_cb_ = cb;
}

void LocalPathPlanner::register_publish_local_shape_path_callback(
    publish_local_path_func_t cb) {
  RCLCPP_INFO(logger_, "register_publish_local_shape_path_callback");
  publish_local_shape_path_cb_ = cb;
}

void LocalPathPlanner::register_publish_twist_callback(
    publish_twist_func_t cb) {
  RCLCPP_INFO(logger_, "register_publish_twist_callback");
  publish_twist_cb_ = cb;
}

void LocalPathPlanner::register_get_robot_velocity_callback(
    get_robot_velocity_func_t cb) {
  RCLCPP_INFO(logger_, "register_get_robot_velocity_callback");
  get_robot_velocity_cb_ = cb;
}

void LocalPathPlanner::update_current_point(point_2d current_point) {
  mtx_.lock();
  // Need to convert the position of the world map to the position of the cost
  // map
  nav_msgs::msg::OccupancyGrid local_costmap =
      cost_map_generator_->getCostmap();
  double resolution = local_costmap.info.resolution;
  if (resolution == 0) {
    RCLCPP_ERROR(logger_,
                 "update current point failed due to invalid cost map");
    mtx_.unlock();
    return;
  }

  double origin_x = local_costmap.info.origin.position.x;
  double origin_y = local_costmap.info.origin.position.y;
  RCLCPP_DEBUG(logger_,
               "world map, current_point(%lf, %lf, %lf), origin(%lf, %lf)",
               current_point.x, current_point.y, current_point.angle, origin_x,
               origin_y);
  world_map_current_point_.x = current_point.x;
  world_map_current_point_.y = current_point.y;
  world_map_current_point_.angle = current_point.angle;
  convert_2d_point_from_world_map_to_cost_map(current_point, origin_x,
                                              origin_y);
  current_point_ = current_point;
  RCLCPP_DEBUG(logger_, "cost map,current_point(%lf, %lf, %lf)",
               current_point_.x, current_point_.y, current_point.angle);
  mtx_.unlock();
}

void LocalPathPlanner::pause_move() {
  geometry_msgs::msg::Twist pause_twist;
  create_pause_twist_object(pause_twist);
  publish_twist(pause_twist);
}

void LocalPathPlanner::create_path_planner_thread() {
  // create sub thread
  RCLCPP_INFO(logger_, "Create local path planner thread");
  running_ = true;
  auto fun = [this]() -> void {
    local_path_planner_function(this);
    pthread_setname_np(pthread_self(), "local_planner");
  };
  local_path_planner_thread_ = std::make_shared<std::thread>(fun);
  RCLCPP_INFO(logger_, "Create local path planner thread successfully");
}

void LocalPathPlanner::local_path_planner_function(void *arg) {
  LocalPathPlanner *p = (LocalPathPlanner *)arg;
  RCLCPP_INFO(p->logger_, "local_path_planner_function");
  p->map_ = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  p->binary_costmap_ = std::make_shared<BinaryCostMap>();

  p->get_local_costmap(*(p->map_));
  p->convert_world_map_path_to_cost_map_path(p->world_map_global_path_);
  p->convert_costmap_to_binary_map(p, *(p->map_), p->binary_costmap_);

  DWAUtil dwa_util = p->dwa_util_;
  dwa_util.set_cost_map(p->binary_costmap_);
  p->dwa_planner_ = std::shared_ptr<DWAPlanner>(new DWAPlanner(&dwa_util));
  while (running_) {
    p->acquire_ondemand_lock();
    p->get_local_costmap(*(p->map_));
    p->convert_world_map_path_to_cost_map_path(p->world_map_global_path_);
    p->convert_costmap_to_binary_map(p, *(p->map_), p->binary_costmap_);
    dwa_util.set_cost_map(p->binary_costmap_);
    p->acquire_timer_lock();
    geometry_msgs::msg::Twist twist;
    p->compute_velocity(p, p->binary_costmap_, twist);
    p->release_timer_lock();
    if (running_) {
      p->publish_twist(p, twist);
    }
    // usleep(80 * 1000);  // sleep 80ms
    p->release_ondemand_lock();
  }
}

void LocalPathPlanner::get_local_costmap(nav_msgs::msg::OccupancyGrid &map) {
  map = cost_map_generator_->getCostmap();
  RCLCPP_DEBUG(logger_, "get_cost_map map size: %ld", map.data.size());
}

void LocalPathPlanner::convert_world_map_path_to_cost_map_path(
    std::vector<point_2d> &global_path) {
  nav_msgs::msg::OccupancyGrid local_costmap =
      cost_map_generator_->getCostmap();
  double origin_x = local_costmap.info.origin.position.x;
  double origin_y = local_costmap.info.origin.position.y;

  uint32_t global_path_size = global_path.size();
  if (global_path_size == 0) {
    RCLCPP_ERROR(logger_, "no global path");
    return;
  }

  RCLCPP_DEBUG(logger_,
               "local cost map origin_x=%lf, origin_y=%lf, global_path_size=%d",
               origin_x, origin_y, global_path_size);
  cost_map_global_path_.clear();
  for (uint32_t i = 0; i < global_path_size; i++) {
    point_2d point;
    point.x = global_path[i].x;
    point.y = global_path[i].y;
    point.angle = global_path[i].angle;
    convert_2d_point_from_world_map_to_cost_map(point, origin_x, origin_y);
    cost_map_global_path_.push_back(point);
  }
}

void LocalPathPlanner::convert_2d_point_from_world_map_to_cost_map(
    point_2d &point, double origin_x, double origin_y) {
  double x = point.x;
  double y = point.y;

  // transfor point from world map to cost map
  point.x = x - origin_x;
  point.y = y - origin_y;

  RCLCPP_DEBUG(logger_, "Convert to position(%lf, %lf, %lf) on image map",
               point.x, point.y, point.angle);
}

void LocalPathPlanner::acquire_ondemand_lock() { ondemand_mtx_.lock(); }

void LocalPathPlanner::release_ondemand_lock() { ondemand_mtx_.unlock(); }

void LocalPathPlanner::acquire_timer_lock() { timer_mtx_.lock(); }

void LocalPathPlanner::release_timer_lock() { timer_mtx_.unlock(); }

void LocalPathPlanner::convert_costmap_to_binary_map(
    LocalPathPlanner *p, nav_msgs::msg::OccupancyGrid &map,
    std::shared_ptr<BinaryCostMap> costmap) {
  RCLCPP_DEBUG(p->logger_, "start convert_costmap_to_binary_map");
  if (costmap == nullptr) {
    RCLCPP_ERROR(p->logger_, "costmap is null");
    return;
  }
  costmap->resolution = map.info.resolution;
  costmap->width = map.info.width;
  costmap->height = map.info.height;
  costmap->origin_x = map.info.origin.position.x;
  costmap->origin_y = map.info.origin.position.y;

  uint32_t size_x = costmap->width;
  uint32_t size_y = costmap->height;
  RCLCPP_DEBUG(p->logger_, "Binary costmap info, size_x:%d, size_y:%d", size_x,
               size_y);
  if ((size_x == 0) || (size_y == 0)) {
    RCLCPP_ERROR(p->logger_,
                 "Conevert binary map failed due to size_x:%d, size_y:%d",
                 size_x, size_y);
    return;
  }

  uint32_t map_size = size_x * size_y;
  costmap->data.reserve(map_size);

  costmap->data.resize(map_size);

  uint32_t malloc_size = costmap->data.size();
  RCLCPP_DEBUG(p->logger_, "malloc_size:%d", malloc_size);

  uint32_t index = 0;
  uint32_t free_count = 0;
  uint32_t obstacle_count = 0;
  for (uint32_t i = 0; i < size_y; ++i) {
    for (uint32_t j = 0; j < size_x; ++j) {
      int8_t value = map.data[index];
      uint8_t data = p->binarization(value);
      costmap->data[index] = data;
      if (data == (uint8_t)CostMap::OBSTACLE) {
        obstacle_count++;
      } else if (data == (uint8_t)CostMap::FREE) {
        free_count++;
      }
      ++index;
    }
  }
  RCLCPP_DEBUG(p->logger_, "free_count:%d, obstacle_count:%d,index:%d",
               free_count, obstacle_count, index);
}

void LocalPathPlanner::print_binary_map(
    std::shared_ptr<BinaryCostMap> costmap) {
  std::string costmap_str;

  for (uint32_t i = 0; i < 20; ++i) {
    costmap_str +=
        "[" + std::to_string(i) + ":" + std::to_string(costmap->data[i]) + "]";
  }
  RCLCPP_WARN(logger_, "Binary costmap_str:%s", costmap_str.c_str());
}

void LocalPathPlanner::print_cost_map(nav_msgs::msg::OccupancyGrid map) {
  std::string costmap_str;

  uint32_t index = 0;
  for (uint32_t i = 0; i < 80; i++) {
    for (uint32_t j = 0; j < 80; j++) {
      costmap_str += std::to_string(map.data[index]) + "";
      index++;
    }
    RCLCPP_WARN(logger_, "%s", costmap_str.c_str());
    costmap_str = "";
  }
}

void LocalPathPlanner::destory_path_planner_thread() {
  RCLCPP_INFO(logger_, "destory_path_planner_thread");
  running_ = false;
  if (local_path_planner_thread_ && local_path_planner_thread_->joinable()) {
    local_path_planner_thread_->join();
    RCLCPP_INFO(logger_, "local path planner thread end");
    local_path_planner_thread_ = nullptr;
  }
  RCLCPP_INFO(logger_, "finish destory local path planner thread");
}

void LocalPathPlanner::set_global_path(
    std::vector<nav_2d_path_t> &p2p_global_path) {
  p2p_path_by_angle_astar_ = p2p_global_path;
}

void LocalPathPlanner::create_stop_twist_object(
    geometry_msgs::msg::Twist &twist) {
  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
}

void LocalPathPlanner::create_pause_twist_object(
    geometry_msgs::msg::Twist &twist) {
  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.linear.z = 0;
  twist.angular.x = 0;
  twist.angular.y = 0;
  twist.angular.z = 0;
}

void LocalPathPlanner::publish_twist(LocalPathPlanner *p,
                                     geometry_msgs::msg::Twist &twist) {
  RCLCPP_DEBUG(p->logger_,
               "Publish velocity_x:%f,velocity_y:%f,velocity_theta:%f",
               twist.linear.x, twist.linear.y, twist.angular.z);

  if (publish_twist_cb_ != nullptr) {
    publish_twist_cb_(twist);
  } else {
    RCLCPP_ERROR(logger_, "publish_twist_cb_ is nullptr");
  }
}

void LocalPathPlanner::publish_twist(geometry_msgs::msg::Twist &twist) {
  RCLCPP_DEBUG(logger_, "Publish velocity_x:%f,velocity_y:%f,velocity_theta:%f",
               twist.linear.x, twist.linear.y, twist.angular.z);

  if (publish_twist_cb_ != nullptr) {
    publish_twist_cb_(twist);
  } else {
    RCLCPP_ERROR(logger_, "publish_twist_cb_ is nullptr");
  }
}

void LocalPathPlanner::get_robot_velocity(Eigen::Vector3f &robot_vel) {
  nav_2d_msgs::msg::Twist2D twist;
  get_robot_velocity_cb_(twist);
  robot_vel[0] = twist.x;
  robot_vel[1] = twist.y;
  robot_vel[2] = twist.theta;
}

void LocalPathPlanner::get_current_point(point_2d &point) {
  mtx_.lock();
  point = current_point_;
  mtx_.unlock();
}

void LocalPathPlanner::get_world_map_current_point(point_2d &point) {
  mtx_.lock();
  point = world_map_current_point_;
  mtx_.unlock();
}

uint8_t LocalPathPlanner::binarization(const int8_t value) {
  if (value >= threshold_) {
    return (uint8_t)CostMap::OBSTACLE;
  } else {
    return (uint8_t)CostMap::FREE;
  }
}

void LocalPathPlanner::compute_velocity(LocalPathPlanner *p,
                                        std::shared_ptr<BinaryCostMap> costmap,
                                        geometry_msgs::msg::Twist &twist) {
  point_2d current_point;
  Trajectory best_traj;
  get_current_point(current_point);
  RCLCPP_DEBUG(
      p->logger_,
      "current point x:%lf,current point y:%lf,current point theta:%lf",
      current_point.x, current_point.y, current_point.angle);

  dwa_planner_->initialize(costmap);
  RCLCPP_DEBUG(p->logger_, "cost_map_global_path size=%ld",
               cost_map_global_path_.size());
  if (current_path_type_ == ((uint8_t)Navigation_Type::P2P_ANGLE_ASTAR)) {
    dwa_planner_->update_plan_and_local_costs(current_point,
                                              p2p_path_by_angle_astar_);
  } else if (current_path_type_ == ((uint8_t)Navigation_Type::P2P)) {
    bool res = dwa_planner_->update_plan_and_local_costs(current_point,
                                                         cost_map_global_path_);
    if (!res) {
      running_ = false;
      RCLCPP_ERROR(p->logger_,
                   "Update plan failed and exit local path planner");
      return;
    }
  } else {
    running_ = false;
    RCLCPP_ERROR(p->logger_, "Navigation failed due to invalid path");
    return;
  }

  Eigen::Vector3f robot_velocity;
  get_robot_velocity(robot_velocity);
  RCLCPP_DEBUG(
      p->logger_,
      "robot_velocity_x:%f,robot_velocity_y:%f,robot_velocity_theta:%f",
      robot_velocity[0], robot_velocity[1], robot_velocity[2]);
  point_2d world_map_current_point;
  get_world_map_current_point(world_map_current_point);
  bool low_speed =
      is_low_speed(world_map_current_point, p->world_map_global_path_);
  best_traj = dwa_planner_->find_best_path(current_point, robot_velocity, twist,
                                           low_speed);
  publish_local_path(best_traj);
  publish_local_shape_path(best_traj);
}

void LocalPathPlanner::publish_local_path(Trajectory &traj) {
  double px, py, pth;
  std::vector<point_2d> point_list;

  for (uint32_t i = 0; i < traj.get_points_size(); ++i) {
    traj.get_point(i, px, py, pth);
    point_2d local_point;
    local_point.x = px;
    local_point.y = py;
    local_point.angle = pth;
    point_list.push_back(local_point);
  }

  double origin_x = map_->info.origin.position.x;
  double origin_y = map_->info.origin.position.y;

  if (publish_local_path_cb_ != nullptr) {
    publish_local_path_cb_(point_list, origin_x, origin_y);
  } else {
    RCLCPP_ERROR(logger_, "publish_local_path_cb_ is nullptr");
  }

  RCLCPP_DEBUG(logger_, "Publish local path(size=%ld) to rviz",
               point_list.size());
}

void LocalPathPlanner::publish_local_shape_path(Trajectory &traj) {
  double px, py, pth;
  std::vector<point_2d> point_list;

  for (uint32_t i = 0; i < traj.get_shape_points_size(); ++i) {
    traj.get_shape_point(i, px, py, pth);
    point_2d local_point;
    local_point.x = px;
    local_point.y = py;
    local_point.angle = pth;
    point_list.push_back(local_point);
  }

  double origin_x = map_->info.origin.position.x;
  double origin_y = map_->info.origin.position.y;

  if (publish_local_shape_path_cb_ != nullptr) {
    publish_local_shape_path_cb_(point_list, origin_x, origin_y);
  } else {
    RCLCPP_ERROR(logger_, "publish_local_shape_path_cb_ is nullptr");
  }

  RCLCPP_DEBUG(logger_, "Publish local shape path(size=%ld) to rviz",
               point_list.size());
}

bool LocalPathPlanner::is_low_speed(point_2d &point,
                                    std::vector<point_2d> &path) {
  uint32_t len = path.size();
  double shortest_dist = 0;
  uint32_t close_point_id = 0;

  for (uint32_t i = 0; i < len; i++) {
    double dist = compute_dist(point, path[i]);
    if (shortest_dist == 0) {
      shortest_dist = dist;
      close_point_id = i;
    } else if (shortest_dist > dist) {
      shortest_dist = dist;
      close_point_id = i;
    }
  }

  if (close_point_id < STARTING_POINT_THRESHOLD) {
    RCLCPP_INFO(logger_,
                "Base is nearby the starting point, the shortest "
                "point(%.2f,%.2f) is %d, dist=%.2f, len=%d",
                point.x, point.y, close_point_id, shortest_dist, len);
    return true;
  }

  uint32_t not_passed_point_count = len - close_point_id;
  if (not_passed_point_count < LAST_POINT_THRESHOLD) {
    RCLCPP_INFO(logger_,
                "Base is nearby the starting point, the shortest "
                "point(%.2f,%.2f) is %d, dist=%.2f, len=%d",
                point.x, point.y, close_point_id, shortest_dist, len);
    return true;
  }
  return false;
}

double LocalPathPlanner::compute_dist(point_2d &first_point,
                                      point_2d &second_point) {
  double delta_x = second_point.x - first_point.x;
  double delta_y = second_point.y - first_point.y;
  double dist = hypot(delta_x, delta_y);
  return dist;
}
} // namespace navigation_manager
} // namespace qrb
