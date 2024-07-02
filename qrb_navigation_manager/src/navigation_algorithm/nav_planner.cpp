/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "navigation_algorithm/astar.hpp"
#include "navigation_algorithm/nav_planner.hpp"

namespace qrb
{
namespace navigation_manager
{

NavPlanner::NavPlanner(const std::shared_ptr<tf2_ros::Buffer>& tf)
{
  astar_planner_ = std::make_unique<navigation_manager::Astar>();
  plan_map_y_len_ = 0;
  plan_map_ = nullptr;
  tf_ = tf;
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "start NavPlanner.");
}

NavPlanner::~NavPlanner()
{
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "Removed NavPlanner.");
}

bool NavPlanner::world_to_map(double world_x, double world_y, uint16_t& map_x, uint16_t& map_y)
{
  // The coordinates of the point are in the first quadrant

  map_x = static_cast<uint16_t>(std::round(world_x / map_resolution_));
  map_y = static_cast<uint16_t>(std::round(world_y / map_resolution_));

  if (map_x < map_x_size_ && map_y < map_y_size_) {
    RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "world to map success .map_x=%d,map_y=%d", map_x,
                map_y);
    return true;
  }

  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "worldToMap failed.map_x=%d,map_y=%d", map_x,
              map_y);
  return false;
}
void NavPlanner::map_to_world(uint16_t map_x, uint16_t map_y, double& world_x, double& world_y)
{
  world_x = map_x * map_resolution_;
  world_y = map_y * map_resolution_;
}

void NavPlanner::map_to_world(float map_x, float map_y, double& world_x, double& world_y)
{
  world_x = map_x * map_resolution_;
  world_y = map_y * map_resolution_;
}

double NavPlanner::squared_distance(geometry_msgs::msg::Pose pose1, geometry_msgs::msg::Pose pose2)
{
  return sqrt(pow(pose1.position.x - pose2.position.x, 2) +
              pow(pose1.position.y - pose2.position.y, 2));
}

/*
//Perform smoothing operations. Prevent detours.
void NavPlanner::smooth_path(
    const geometry_msgs::msg::Pose & goal,
    nav_msgs::msg::Path & plan)
{
    geometry_msgs::msg::PoseStamped goal_copy;

    if (plan.poses.size() >= 2) {
        auto second_to_last_pose = plan.poses.end()[-2];
        auto last_pose = plan.poses.back();
        if (squared_distance(last_pose.pose, second_to_last_pose.pose) >
            squared_distance(goal, second_to_last_pose.pose)) {
            plan.poses.back().pose = goal;
            return;
        }
    }

    goal_copy.pose = goal;
    plan.poses.push_back(goal_copy);
}
*/
// Initialize the plan map and apply for memory.
// plan_map_ [i][j], Where i represents the number of rows y, and j represents the number of columns
// x
void NavPlanner::init_plan_map(uint32_t map_x_size, uint32_t map_y_size)
{
  int i;
  int map_x = map_x_size;
  int map_y = map_y_size;

  if (plan_map_y_len_ > 0) {
    for (i = 0; i < plan_map_y_len_; i++) {
      delete[] plan_map_[i];
    }
  }
  delete[] plan_map_;
  // map_y represents the number of rows,
  plan_map_ = new uint8_t*[map_y];

  for (i = 0; i < map_y; i++) {
    plan_map_[i] = new uint8_t[map_x];
  }
  plan_map_y_len_ = map_y;
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "init plan map finish x= %d,y=%d,pladd=%p.", map_x,
              map_y, &plan_map_[0][0]);
}

void NavPlanner::update_global_map(nav_msgs::msg::OccupancyGrid& global_map)
{
  map_x_size_ = global_map.info.width;
  map_y_size_ = global_map.info.height;
  costmap_ = global_map.data;
  map_resolution_ = global_map.info.resolution;

  set_plan_map();
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "set map done");
}

void NavPlanner::update_narrow_area(std::vector<narrow_info>& narr_list)
{
  // Convert the arrow coordinates to map coordinates.
  if (astar_planner_.get()) {
    uint32_t len = narr_list.size();
    for (uint32_t i = 0; i < len; i++) {
      narrow_info info = narr_list[i];
      uint16_t map_x, map_y;
      world_to_map(info.marked_point1->x, info.marked_point1->y, map_x, map_y);
      narr_list[i].marked_point1->x = map_x;
      narr_list[i].marked_point1->y = map_y;
      world_to_map(info.marked_point2->x, info.marked_point2->y, map_x, map_y);
      narr_list[i].marked_point2->x = map_x;
      narr_list[i].marked_point2->y = map_y;
      world_to_map(info.area.point1_x, info.area.point1_y, map_x, map_y);
      narr_list[i].area.point1_x = map_x;
      narr_list[i].area.point1_y = map_y;
      world_to_map(info.area.point2_x, info.area.point2_y, map_x, map_y);
      narr_list[i].area.point2_x = map_x;
      narr_list[i].area.point2_y = map_y;
      world_to_map(info.area.point3_x, info.area.point3_y, map_x, map_y);
      narr_list[i].area.point3_x = map_x;
      narr_list[i].area.point3_y = map_y;
      world_to_map(info.area.point4_x, info.area.point4_y, map_x, map_y);
      narr_list[i].area.point4_x = map_x;
      narr_list[i].area.point4_y = map_y;
    }
    astar_planner_->set_narrow_info(narr_list);
  }
}

// Obtain the map and convert it and its corresponding cost value to the map under the navigation.
// Reserved v = COST_NEUTRAL + COST_FACTOR * v;
void NavPlanner::set_plan_map(void)
{
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "set plan map.");
  uint8_t cost_value;

  uint32_t costmap_index = 0;
  // init plan map.
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "init plan map");
  init_plan_map(map_x_size_, map_y_size_);
  for (int i = 0; i < map_y_size_; i++) {
    for (int j = 0; j < map_x_size_; j++, costmap_index++) {
      // plan_map_[i][j] = COST_OBS;
      cost_value = costmap_[costmap_index];
      plan_map_[i][j] = cost_value;
    }
  }
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "set plan map finish.");
}

/* Obtain the star path and convert it to a pose path in the world coordinate system */
bool NavPlanner::make_pathplan(const point_2d& start, const point_2d& goal, double tolerance,
                               std::vector<point_2d>& path)
{
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "make path plan.");
  double world_x, world_y;
  uint16_t plan_start[2], plan_goal[2];
  std::vector<float> path_height;
  std::vector<float> path_weight;

  path.clear();

  world_x = start.x;
  world_y = start.y;
  world_to_map(world_x, world_y, plan_start[0], plan_start[1]);

  world_x = goal.x;
  world_y = goal.y;
  world_to_map(world_x, world_y, plan_goal[0], plan_goal[1]);

  RCLCPP_INFO(rclcpp::get_logger("nav_planner"),
              "Making plan from (%.2f,%.2f) to (%.2f,%.2f), resolution=%f", start.x, start.y,
              goal.x, goal.y, map_resolution_);

  if ((map_y_size_ == 0) || (map_x_size_ == 0)) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_planner"), "Map(%d,%d) is invalid", map_y_size_,
                 map_x_size_);
    return false;
  }
  // X represents the number of columns, y represents the number of rows
  astar_planner_->set_gridmap(plan_map_, map_y_size_, map_x_size_);
  astar_planner_->set_map_start_goal_vertex(plan_start, plan_goal);
  if (is_pose_outofdata()) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_planner"), "Astar pose out of data");
    return false;
  }

  // use astar get path
  if (astar_planner_->get_astar_path(path_height, path_weight)) {
    // parse astar path.
    parse_plan_from_grid(path_height, path_weight, path);
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("nav_planner"), "Failed to create a plan for the goal");
  }

  return !path.empty();
}

// Convert the path in the grid map to the real path in the world.
void NavPlanner::parse_plan_from_grid(std::vector<uint16_t> path_height,
                                      std::vector<uint16_t> path_weight,
                                      std::vector<point_2d>& path)
{
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "parse_plan_from_grid.");
  uint16_t grid_x;
  uint16_t grid_y;
  double world_x, world_y;
  point_2d pose;

  for (int i = 0; i < path_weight.size(); i++) {
    grid_x = path_weight[i];  // path_y represents columns.
    grid_y = path_height[i];  // path_x represents rows.

    map_to_world(grid_x, grid_y, world_x, world_y);
    pose.x = world_x;
    pose.y = world_y;
    pose.angle = 0;
    path.push_back(pose);
    RCLCPP_DEBUG(rclcpp::get_logger("nav_planner"), "parse_plan x=%f,y=%f", world_x, world_y);
  }
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "parse_plan_from_grid finish.");
}

void NavPlanner::parse_plan_from_grid(std::vector<float> path_height,
                                      std::vector<float> path_weight, std::vector<point_2d>& path)
{
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "parse_plan_from_grid.");
  float grid_x;
  float grid_y;
  double world_x, world_y;
  point_2d pose;

  for (int i = 0; i < path_weight.size(); i++) {
    grid_x = path_weight[i];  // path_y represents columns.
    grid_y = path_height[i];  // path_x represents rows.

    map_to_world(grid_x, grid_y, world_x, world_y);
    pose.x = world_x;
    pose.y = world_y;
    pose.angle = 0;
    path.push_back(pose);
    RCLCPP_DEBUG(rclcpp::get_logger("nav_planner"), "parse_plan x=%f,y=%f", world_x, world_y);
  }
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "parse_plan_from_grid finish.");
}

void NavPlanner::clear_plan_map_cell(uint16_t map_x, uint16_t map_y)
{
  // costmap_->setCost(map_x, map_y, nav2_costmap_2d::FREE_SPACE);
}

std::vector<point_2d> NavPlanner::create_plan(const point_2d& start, const point_2d& goal)
{
  // unsigned int max_x_start, max_y_start, max_x_goal, max_y_goal;
  std::vector<point_2d> nav_path;
  point_2d pose;
  // Determine if goal and start are valid.
  // The tolerance function has not been implemented
  /* Block this part of the check.
      if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, max_x_start,
     max_y_start)) { throw nav2_core::StartOutsideMapBounds( "Start Coordinates of(" +
     std::to_string(start.pose.position.x) + ", " + std::to_string(start.pose.position.y) + ") was
     outside bounds");
      }

      if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, max_x_goal, max_y_goal))
     { throw nav2_core::GoalOutsideMapBounds( "Goal Coordinates of(" +
     std::to_string(goal.pose.position.x) + ", " + std::to_string(goal.pose.position.y) + ") was
     outside bounds");
      }

      if (costmap_->getCost(max_x_start, max_y_start) == nav2_costmap_2d::LETHAL_OBSTACLE) {
      throw nav2_core::StartOccupied(
              "Start Coordinates of(" + std::to_string(start.pose.position.x) + ", " +
              std::to_string(start.pose.position.y) + ") was in lethal cost");
      }

      if (costmap_->getCost(max_x_goal, max_y_goal) == nav2_costmap_2d::LETHAL_OBSTACLE) {
      throw nav2_core::GoalOccupied(
              "Goal Coordinates of(" + std::to_string(goal.pose.position.x) + ", " +
              std::to_string(goal.pose.position.y) + ") was in lethal cost");
      }
  */
  // Update planner based on the new costmap size

  // Corner case of the start(x,y) = goal(x,y)
  if (start.x == goal.x && start.y == goal.y) {
    pose.x = start.x;
    pose.y = start.y;

    nav_path.push_back(pose);
    return nav_path;
  }

  // Create a plan, make a plan, and finally output the path of the real-world map.
  if (!make_pathplan(start, goal, 0, nav_path)) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_planner"), "Failed to create path");
    return nav_path;
  }
  RCLCPP_ERROR(rclcpp::get_logger("nav_planner"), " created path ok");
  return nav_path;
}

bool NavPlanner::is_pose_outofdata(void)
{
  if (!astar_planner_.get() || astar_planner_->map_height_max_ != map_y_size_ ||
      astar_planner_->map_width_max_ != map_x_size_) {
    RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "failed: map size mismatch");
    return true;
  }
  return false;
}

}  // namespace navigation_manager
}  // namespace qrb