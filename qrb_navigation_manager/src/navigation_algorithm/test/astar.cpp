/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include <vector>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "navigation_algorithm/astar.hpp"

namespace qrb
{
namespace navigation_manager
{

// Sort from large to small.
bool node_cmp(navigation_manager::Astar::AstarNode* node1,
              navigation_manager::Astar::AstarNode* node2)
{
  return node1->f_cost > node2->f_cost;
}

Astar::Astar(void)
{
  node_sign_ = NULL;
  grid_map_ = NULL;
  x_axis_max = 0;
  y_axis_max = 0;
}
Astar::~Astar(void)
{
  if (node_sign_) {
    delete[] node_sign_;
  }
  if (!openlist_.empty()) {
    for (auto it = openlist_.begin(); it != openlist_.end(); it++) {
      delete *it;
    }
    openlist_.erase(openlist_.begin(), openlist_.end());
  }
  if (!closelist_.empty()) {
    for (auto it = closelist_.begin(); it != closelist_.end(); it++) {
      delete *it;
    }
    closelist_.erase(closelist_.begin(), closelist_.end());
  }
}

void Astar::init_gridmap(uint8_t** map, uint16_t map_x, uint16_t map_y)
{
  int i, j;

  if (x_axis_max > 0) {
    for (i = 0; i < x_axis_max; i++) {
      delete[] grid_map_[i];
    }
  }
  delete[] grid_map_;

  grid_map_ = new uint8_t*[map_x];
  for (i = 0; i < map_x; i++) {
    grid_map_[i] = new uint8_t[map_y];
  }

  for (i = 0; i < map_x; i++) {
    for (j = 0; j < map_y; j++) {
      grid_map_[i][j] = map[i][j];
    }
  }
}

void Astar::set_gridmap(uint8_t** map, uint16_t map_x, uint16_t map_y)
{
  // init_gridmap(map,map_x, map_y);
  grid_map_ = map;
  x_axis_max = map_x;
  y_axis_max = map_y;
}
void Astar::set_map_start_goal_vertex(uint16_t* start, uint16_t* goal)
{
  start_index_[0] = start[0];
  start_index_[1] = start[1];
  goal_index_[0] = goal[0];
  goal_index_[1] = goal[1];
}

// Search for the surrounding points of the current center point in a cross direction,
// so there are a maximum of four points. Returns the number of points found during the search.
uint8_t Astar::get_next_node_index(uint16_t center_x, uint16_t center_y, uint16_t* x_axis,
                                   uint16_t* y_axis)
{
  uint16_t x;
  uint16_t y;
  uint8_t offset = 0;
  uint16_t index = 0;

  node_sign_[center_x + y_axis_max * center_y] = true;
  if (center_x >= 1) {  // up
    x = center_x - 1;
    y = center_y;
    // index = x*y_axis_max + y;
    index = y * x_axis_max + x;
    if (node_sign_[index] == false) {  // add vertex
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
      node_sign_[index] == true;
    }
  }

  if (center_x + 1 <= x_axis_max - 1) {  // down
    x = center_x + 1;
    y = center_y;
    // index = x*y_axis_max + y;
    index = y * x_axis_max + x;
    if (node_sign_[index] == false) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
      node_sign_[index] == true;
    }
  }

  if (center_y + 1 <= y_axis_max - 1) {  // right
    x = center_x;
    y = center_y + 1;
    // index = x*y_axis_max + y;
    index = y * x_axis_max + x;
    if (node_sign_[index] == false) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
      node_sign_[index] == true;
    }
  }

  if (center_y >= 1) {  // left
    x = center_x;
    y = center_y - 1;
    // index = x*y_axis_max + y;
    index = y * x_axis_max + x;
    if (node_sign_[index] == false) {  // add vertex
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
      node_sign_[index] == true;
    }
  }

  return offset;
}

// Reinitialize the data structures used by some algorithms.
void Astar::set_astar_arr(void)
{
  if (node_sign_) {
    delete[] node_sign_;
  }
  if (!openlist_.empty()) {
    for (auto it = openlist_.begin(); it != openlist_.end(); it++) {
      delete *it;
    }
    openlist_.erase(openlist_.begin(), openlist_.end());
  }
  if (!closelist_.empty()) {
    for (auto it = closelist_.begin(); it != closelist_.end(); it++) {
      delete *it;
    }
    closelist_.erase(closelist_.begin(), closelist_.end());
  }

  node_sign_ = new bool[x_axis_max * y_axis_max];
  memset(node_sign_, false, (x_axis_max * y_axis_max) * sizeof(bool));
}

bool Astar::get_astar_path(std::vector<uint16_t>& path_x, std::vector<uint16_t>& path_y)
{
  uint16_t cycle = std::max(x_axis_max * y_axis_max, x_axis_max + y_axis_max);
  AstarNode* node;
  AstarNode* present_node;
  AstarNode* father_node;
  uint16_t goal_x = goal_index_[0];
  uint16_t goal_y = goal_index_[1];
  uint16_t start_x = start_index_[0];
  uint16_t start_y = start_index_[1];
  uint8_t node_num;
  uint16_t node_x_list[4];
  uint16_t node_y_list[4];
  uint16_t i;

  set_astar_arr();
  // Initialize the starting node.
  node = new AstarNode(start_y, start_x);
  node->g_cost = 0.0;
  node->h_cost = hypot(goal_x - start_x, goal_y - start_y);
  node->f_cost = node->h_cost + node->g_cost;
  node->parent = NULL;

  // add start node in openlist_.
  openlist_.push_back(node);
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar start %d.", cycle);
  while (cycle--) {
    if (openlist_.empty()) {
      // no node search.
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "failed,openlist empty");
      return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar running  open=%d cycle = %d.",
                openlist_.size(), cycle);
    // openlist Perform F cost sorting
    sort(openlist_.begin(), openlist_.end(), node_cmp);

    present_node = openlist_.back();

    openlist_.pop_back();

    // Determine if the current node is the endpoint.
    if (present_node->x_axis == goal_x && present_node->y_axis == goal_y) {
      // found the path
      calculate_path_from_node(present_node, path_x, path_y);
      return true;
    }

    // Put the current node into the close list.
    closelist_.push_back(present_node);
    father_node = present_node;
    memset(node_x_list, 0, sizeof(uint16_t) * 4);
    memset(node_y_list, 0, sizeof(uint16_t) * 4);

    node_num =
        get_next_node_index(father_node->x_axis, father_node->y_axis, node_x_list, node_y_list);

    for (i = 0; i < node_num; i++) {
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar running  map_value=%d,node_num=%d",
                  grid_map_[node_x_list[i]][node_y_list[i]], node_num);
      if (grid_map_[node_x_list[i]][node_y_list[i]] < COST_THRESHOLD) {
        // add new node.
        node = new AstarNode(node_y_list[i], node_x_list[i]);
        node->g_cost = father_node->g_cost + 1;
        node->h_cost = hypot(goal_x - node->x_axis, goal_y - node->y_axis);
        node->f_cost = node->h_cost + node->g_cost;
        node->parent = father_node;
        // Place the points around the current node in the openlist.
        openlist_.push_back(node);
        RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar running  get new node");
      }
    }
  }
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar end  %d.", cycle);
  // No path found in search
  return 0;
}

// After finding the endpoint, backtrack the entire path through the node of the endpoint
// and save the coordinates of x and y
int Astar::calculate_path_from_node(Astar::AstarNode* node, std::vector<uint16_t>& path_x,
                                    std::vector<uint16_t>& path_y)
{
  uint16_t len = 0;

  if (node == NULL)
    return -1;

  // clear old path
  if (!path_x.empty()) {
    path_x.erase(path_x.begin(), path_x.end());
  }
  if (!path_y.empty()) {
    path_y.erase(path_y.begin(), path_y.end());
  }

  for (auto it = node; it != NULL; it = it->parent) {
    path_x.push_back(it->x_axis);
    path_y.push_back(it->y_axis);
    len = len + 1;
  }
  return len;
}

}  // namespace navigation_manager
}  // namespace qrb
