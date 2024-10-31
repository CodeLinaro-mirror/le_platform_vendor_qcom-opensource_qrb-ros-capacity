/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_algorithm/astar.hpp"

#include <stdio.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <vector>

#include "navigation_algorithm/nav_planner.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace cv;

namespace qrb
{
namespace navigation_manager
{

#define CHECK_CIRCLE_1 (3)
#define CHECK_CIRCLE_2 (5)

bool node_cmp(navigation_manager::Astar::AstarNode * node1,
    navigation_manager::Astar::AstarNode * node2)
{
  return node1->f_cost > node2->f_cost;
}

Astar::Astar(void)
{
  node_sign_ = NULL;
  arr_height_ = 0;
  grid_map_ = NULL;
  map_height_max_ = 0;
  map_width_max_ = 0;
  costarr_ = NULL;
  curp_ = NULL;
  nextp_ = NULL;
  overp_ = NULL;
  pb1_ = NULL;
  pb2_ = NULL;
  pb3_ = NULL;

  npathbuf_ = 0;
  npath_ = 0;
  path_step_ = 0.5;  // 0.5 pixel
  have_narrow_area_ = false;

  start_index_[0] = 0;
  goal_index_[0] = 0;
  start_index_[1] = 0;
  goal_index_[1] = 0;
}
Astar::~Astar(void)
{
  int i;

  if (arr_height_ > 0) {
    for (i = 0; i < arr_height_; i++) {
      delete[] node_sign_[i];
      delete[] pending_[i];
      delete[] potarr_[i];
      delete[] costarr_[i];
      delete[] gradx_[i];
      delete[] grady_[i];
    }
    delete[] node_sign_;
    delete[] pending_;
    delete[] potarr_;
    delete[] costarr_;
    delete[] gradx_;
    delete[] grady_;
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

  if (pb1_ != NULL) {
    for (i = 0; i < PRIORITYBUFSIZE; i++) {
      delete[] pb1_[i];
    }
    delete[] pb1_;
  }
  if (pb2_ != NULL) {
    for (i = 0; i < PRIORITYBUFSIZE; i++) {
      delete[] pb2_[i];
    }
    delete[] pb2_;
  }
  if (pb3_ != NULL) {
    for (i = 0; i < PRIORITYBUFSIZE; i++) {
      delete[] pb3_[i];
    }
    delete[] pb3_;
  }
}

void Astar::init_2d_array(uint16_t map_height, uint16_t map_width)
{
  int i;

  if (arr_height_ > 0) {
    for (i = 0; i < arr_height_; i++) {
      delete[] node_sign_[i];
      delete[] pending_[i];
      delete[] potarr_[i];
      delete[] costarr_[i];
      delete[] gradx_[i];
      delete[] grady_[i];
    }
    delete[] node_sign_;
    delete[] pending_;
    delete[] potarr_;
    delete[] costarr_;
    delete[] gradx_;
    delete[] grady_;
  }

  node_sign_ = new uint8_t *[map_height];
  pending_ = new bool *[map_height];
  potarr_ = new float *[map_height];
  costarr_ = new COSTTYPE *[map_height];
  gradx_ = new float *[map_height];
  grady_ = new float *[map_height];

  for (i = 0; i < map_height; i++) {
    node_sign_[i] = new uint8_t[map_width];
    memset(node_sign_[i], 0, (map_width) * sizeof(uint8_t));

    pending_[i] = new bool[map_width];
    potarr_[i] = new float[map_width];
    costarr_[i] = new COSTTYPE[map_width];
    gradx_[i] = new float[map_width];
    grady_[i] = new float[map_width];
  }

  arr_height_ = map_height;
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "init 2d array x=%d y=%d", map_height, map_width);
}

void Astar::set_gridmap(uint8_t ** map, uint16_t map_x, uint16_t map_y)
{
  grid_map_ = map;
  map_height_max_ = map_x;
  map_width_max_ = map_y;
  init_2d_array(map_height_max_, map_width_max_);
}
void Astar::set_map_start_goal_vertex(uint16_t * start, uint16_t * goal)
{
  start_index_[0] = start[1];  // high
  start_index_[1] = start[0];  // width
  goal_index_[0] = goal[1];    // high
  goal_index_[1] = goal[0];    // width

  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "start(%d, %d), goal(%d, %d)", start_index_[0],
      start_index_[1], goal_index_[0], goal_index_[1]);
}

uint8_t Astar::get_next_node_index(uint16_t center_x,
    uint16_t center_y,
    uint16_t * x_axis,
    uint16_t * y_axis)
{
  uint16_t x;
  uint16_t y;
  uint8_t offset = 0;

  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "center x=%d,y=%d ", center_x, center_y);
  node_sign_[center_x][center_y] = 0x1;
  if (center_x >= 1) {  // down
    x = center_x - 1;
    y = center_y;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }

  if (center_x + 1 <= map_height_max_ - 1) {  // up
    x = center_x + 1;
    y = center_y;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }
  if (center_y + 1 <= map_width_max_ - 1) {  // right
    x = center_x;
    y = center_y + 1;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }
  if (center_y >= 1) {  // left
    x = center_x;
    y = center_y - 1;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }

  if (center_x >= 1 && center_y >= 1) {  // down&left
    x = center_x - 1;
    y = center_y - 1;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }

  if (center_x >= 1 && (center_y + 1 <= map_width_max_ - 1)) {  // down&right
    x = center_x - 1;
    y = center_y + 1;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }

  if ((center_x + 1 <= map_height_max_ - 1) && center_y >= 1) {  // up&left
    x = center_x + 1;
    y = center_y - 1;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }

  if ((center_x + 1 <= map_height_max_ - 1) && (center_y + 1 <= map_width_max_ - 1)) {  // up&right
    x = center_x + 1;
    y = center_y + 1;
    if (node_sign_[x][y] == 0) {
      x_axis[offset] = x;
      y_axis[offset] = y;
      offset = offset + 1;
    }
  }
  return offset;
}

void Astar::set_astar_arr(void)
{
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

float Astar::get_node_g_cost(uint16_t * node_1_axis, uint16_t * node_2_axis)
{
  float g_cost = 1.0;
  g_cost = hypot(node_1_axis[0] - node_2_axis[0], node_1_axis[1] - node_2_axis[1]);
  return g_cost;
}

/* interface to get astar global path */
bool Astar::get_astar_path(std::vector<uint16_t> & path_x, std::vector<uint16_t> & path_y)
{
  int cycle = std::max(map_height_max_ * map_width_max_, map_height_max_ + map_width_max_);
  AstarNode * node;
  AstarNode * present_node;
  AstarNode * father_node;
  uint16_t goal_x = goal_index_[0];
  uint16_t goal_y = goal_index_[1];
  uint16_t start_x = start_index_[0];
  uint16_t start_y = start_index_[1];
  uint8_t node_num;
  uint16_t node_x_list[8];
  uint16_t node_y_list[8];
  uint16_t i;
  float node_g_cost;

  set_astar_arr();
  node = new AstarNode(start_x, start_y);
  node->g_cost = 0.0;
  node->h_cost = hypot(goal_x - start_x, goal_y - start_y);
  node->f_cost = node->h_cost + node->g_cost;
  node->parent = NULL;

  // add start node in openlist_.
  openlist_.push_back(node);

  while (cycle--) {
    if (openlist_.empty()) {
      // no node search.
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "failed,openlist empty");
      return false;
    }
    sort(openlist_.begin(), openlist_.end(), node_cmp);
    present_node = openlist_.back();
    openlist_.pop_back();

    if (present_node->x_axis == goal_x && present_node->y_axis == goal_y) {
      // found the path
      calculate_path_from_node(present_node, path_x, path_y);
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar search successfully \n");
      return true;
    }

    closelist_.push_back(present_node);
    father_node = present_node;
    memset(node_x_list, 0, sizeof(uint16_t) * 8);
    memset(node_y_list, 0, sizeof(uint16_t) * 8);

    node_num =
        get_next_node_index(father_node->x_axis, father_node->y_axis, node_x_list, node_y_list);

    for (i = 0; i < node_num; i++) {
      if (grid_map_[node_x_list[i]][node_y_list[i]] < COST_THRESHOLD) {
        // add new node.
        node = new AstarNode(node_x_list[i], node_y_list[i]);
        node->g_cost = father_node->g_cost + hypot(father_node->x_axis - node_x_list[i],
                                                 father_node->y_axis - node_y_list[i]);
        ;
        node->h_cost = hypot(goal_x - node->x_axis, goal_y - node->y_axis);
        node->f_cost = node->h_cost + node->g_cost;
        node->parent = father_node;
        if (node_sign_[node_x_list[i]][node_y_list[i]] == 0) {
          openlist_.push_back(node);
          node_sign_[node_x_list[i]][node_y_list[i]] = 0x1;
        } else
          delete node;
      }
    }
  }
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "astar search failed, no path found  %d.", cycle);
  return 0;
}

/* interface to get astar global path */
bool Astar::get_astar_path(std::vector<float> & path_height, std::vector<float> & path_width)
{
  int cycle = std::max(map_height_max_ * map_width_max_, map_height_max_ + map_width_max_);

#ifdef USE_POTENTIAL  // Use potential cost to get path

  if (have_narrow_area_) {
    init_gridmap_narrow_area(grid_map_, map_height_max_, map_width_max_, narrow_list_, 0.5);
  }

  uint16_t start_backup[2];
  uint16_t goal_backup[2];
  std::vector<uint16_t> start_free;
  std::vector<uint16_t> goal_free;
  bool start_in_obstacle = false;
  bool goal_in_obstacle = false;

  init_costmap();
  init_priority_buff(true);

  if (costarr_[start_index_[0]][start_index_[1]] >= (COST_OBS - 1)) {
    if (!check_point_obstacle(start_index_, start_free, CHECK_CIRCLE_1)) {
      if (!check_point_obstacle(start_index_, start_free, CHECK_CIRCLE_2)) {
        printf("get_astar_path: start is invalid \n");
        return false;
      }
    }
    //
    start_backup[0] = start_index_[0];
    start_backup[1] = start_index_[1];
    start_index_[0] = start_free[0];
    start_index_[1] = start_free[1];
    start_in_obstacle = true;
  }

  // check goal if in obstacle.
  if (costarr_[goal_index_[0]][goal_index_[1]] >= (COST_OBS - 1)) {
    if (!check_point_obstacle(goal_index_, goal_free, CHECK_CIRCLE_1)) {
      if (!check_point_obstacle(goal_index_, goal_free, CHECK_CIRCLE_2)) {
        printf("get_astar_path: goal is invalid \n");
        return false;
      }
    }
    //
    goal_backup[0] = goal_index_[0];
    goal_backup[1] = goal_index_[1];
    goal_index_[0] = goal_free[0];
    goal_index_[1] = goal_free[1];
    goal_in_obstacle = true;
  }

  init_cost(goal_index_[0], goal_index_[1], 0);

  bool res = calculate_potential_map(cycle);
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "calculate_potential_map result= %d ,cycle = %d.",
      res, cycle);
  if (!res) {
    return false;
  }

  calc_path(cycle);
  get_pot_path(path_height, path_width);

  // add the obstacle point
  if (start_in_obstacle) {
    path_height.insert(path_height.begin(), start_backup[0]);
    path_width.insert(path_width.begin(), start_backup[1]);
  }
  if (goal_in_obstacle) {
    path_height.push_back(goal_backup[0]);
    path_width.push_back(goal_backup[1]);
  }

  // smooth
  path_smooth(path_height, path_width);

  // draw global path without narrow
  int pixel2 = 5;
  Mat image_costmap2(
      map_height_max_ * pixel2, map_width_max_ * pixel2, CV_8UC3, Scalar(125, 125, 125));

  for (int i = 0; i < map_height_max_ - 1; i++) {
    for (int j = 0; j < map_width_max_ - 1; j++) {
      debug_plot_costmap(&image_costmap2, j * pixel2, i * pixel2, pixel2, costarr_[i][j]);
    }
  }
  if (npath_ > 0 && npath_ < cycle)
    debug_plot_path(&image_costmap2, path_width, path_height, path_height.size(), pixel2);

  // Need to remove this line, otherwise build failed with recipe
  imwrite("test_without_narrow.png", image_costmap2);  // build failed

  if (check_path_in_narrow_area(path_width, path_height, narrow_list_)) {
    pathx_.assign(path_width.begin(), path_width.end());
    pathy_.assign(path_height.begin(), path_height.end());
    npath_ = pathx_.size();
    printf("debug update path size = %d\n", npath_);
  }

  //#ifdef DEBUG
  FILE * file3 = fopen("costarr_map.txt", "w");
  FILE * file2 = fopen("pot_map.txt", "w");
  FILE * file = fopen("grid_map.txt", "w");
  if (file2 == NULL || file3 == NULL) {
    printf("error open file");
  }

  // print updated cost map
  for (int i = 0; i < map_height_max_; i++) {
    for (int j = 0; j < map_width_max_; j++) {
      fprintf(file2, "%.0f\t\t", potarr_[i][j], sizeof(potarr_[i][j]));
      fprintf(file3, "%d\t\t", costarr_[i][j], sizeof(costarr_[i][j]));
      fprintf(file, "%d\t", grid_map_[i][j], sizeof(grid_map_[i][j]));
    }
    fprintf(file2, "\n");
    fprintf(file3, "\n");
    fprintf(file, "\n");
  }
  fclose(file2);
  fclose(file3);
  fclose(file);

  int pixel = 5;
  Mat image_costmap(
      map_height_max_ * pixel, map_width_max_ * pixel, CV_8UC3, Scalar(125, 125, 125));

  for (int i = 0; i < map_height_max_ - 1; i++) {
    for (int j = 0; j < map_width_max_ - 1; j++) {
      debug_plot_costmap(&image_costmap, j * pixel, i * pixel, pixel, costarr_[i][j]);
    }
  }
  if (npath_ > 0 && npath_ < cycle)
    debug_plot_path(&image_costmap, path_width, path_height, path_width.size(), pixel);

  // draw narrow area
  debug_narrow_area(&image_costmap, pixel, narrow_list_);

  // Need to remove this line, otherwise build failed with recipe
  imwrite("test.png", image_costmap);  // build failed
  //#endif

  return true;
#endif
}

// After finding the end point, trace back the entire path through the node of the end point
// and save the coordinates of x and y
int Astar::calculate_path_from_node(Astar::AstarNode * node,
    std::vector<uint16_t> & path_x,
    std::vector<uint16_t> & path_y)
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
    path_x.insert(path_x.begin(), it->x_axis);
    path_y.insert(path_y.begin(), it->y_axis);
    len = len + 1;
  }
  return len;
}

/**************************potential function for astar **************************/

// get cost map.
void Astar::init_costmap(void)
{
  COSTTYPE ** cm = costarr_;

  if (grid_map_ == NULL)
    return;

  for (int i = 0; i < map_height_max_; i++) {
    for (int j = 0; j < map_width_max_; j++) {
      cm[i][j] = COST_OBS;
      int v = grid_map_[i][j];
      if (v <= COST_OBS_ROS) {
        v = COST_NEUTRAL + COST_FACTOR * v;
        if (v >= COST_OBS) {
          v = COST_OBS - 1;
        } else
          v = v * COST_GRAD;
        cm[i][j] = v;
      } else if (v == COST_UNKNOWN_ROS) {
        v = COST_OBS - 1;
        cm[i][j] = v;
      }
    }
  }

  // outer bounds of cost array
  for (int i = 0; i < map_height_max_; i++) {
    cm[i][0] = COST_OBS;
    cm[i][map_width_max_ - 1] = COST_OBS;
  }
  for (int i = 0; i < map_width_max_; i++) {
    cm[map_height_max_ - 1][i] = COST_OBS;
    cm[0][i] = COST_OBS;
  }
}

// inserting onto the priority blocks

#define push_cur(h, w)                                                                             \
  {                                                                                                \
    push_priority(curp_, &curpe_, h, w);                                                           \
  }
#define push_next(h, w)                                                                            \
  {                                                                                                \
    push_priority(nextp_, &nextpe_, h, w);                                                         \
  }
#define push_over(h, w)                                                                            \
  {                                                                                                \
    push_priority(overp_, &overpe_, h, w);                                                         \
  }

// inserting onto the priority blocks
inline void Astar::push_priority(int ** pbuff, int * point_index, int h, int w)
{
  int index = *point_index;

  if (pbuff == NULL || pending_ == NULL) {
    std::cout << "push_priority address error" << std::endl;
    return;
  }

  RCLCPP_DEBUG(rclcpp::get_logger("nav_planner"),
      "h=%d,w=%d,map_height_max_=%d,pending_[h][w]=%d,grid_map_[h][w]=%d,index=%d", h, w,
      map_height_max_, pending_[h][w], grid_map_[h][w], index);

  if (h >= 0 && w >= 0 && h < map_height_max_ && w < map_width_max_ && !pending_[h][w] &&
      costarr_[h][w] < COST_OBS && index < PRIORITYBUFSIZE) {
    // std::cout << "push_priority:h: " <<h<<"w:"<<w<<"index"<<index << std::endl;
    // RCLCPP_DEBUG(rclcpp::get_logger("nav_planner"), "push_priority.......");
    pbuff[index][0] = h;
    pbuff[index][1] = w;
    pending_[h][w] = true;
    *point_index = index + 1;
  }
}

// initialize a goal-type cost for starting propagation
void Astar::init_cost(int h, int w, float v)
{
  potarr_[h][w] = v;
  push_cur(h, w + 1);
  push_cur(h, w - 1);
  push_cur(h - 1, w);
  push_cur(h + 1, w);
  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "init_cost done.");
}

// Set up navigation potential arrays for new propagation
void Astar::init_priority_buff(bool keepit)
{
  int i, j;

  // reset values in propagation arrays
  for (i = 0; i < map_height_max_; i++) {
    for (j = 0; j < map_width_max_; j++) {
      potarr_[i][j] = POT_HIGH;
      if (!keepit)
        costarr_[i][j] = COST_NEUTRAL;
      gradx_[i][j] = 0.0;
      grady_[i][j] = 0.0;
    }
  }

  // priority buffers
  pb1_ = new int *[PRIORITYBUFSIZE];
  pb2_ = new int *[PRIORITYBUFSIZE];
  pb3_ = new int *[PRIORITYBUFSIZE];

  for (i = 0; i < PRIORITYBUFSIZE; i++) {
    pb1_[i] = new int[2];
    pb2_[i] = new int[2];
    pb3_[i] = new int[2];
  }

  curT = COST_OBS;
  curp_ = (int **)pb1_;
  curpe_ = 0;
  nextp_ = (int **)pb2_;
  nextpe_ = 0;
  overp_ = (int **)pb3_;
  overpe_ = 0;

  // init pending.
  for (i = 0; i < map_height_max_; i++) {
    memset(pending_[i], 0, map_width_max_ * sizeof(bool));
  }

  // set goal potential as 0.
  // init_cost(goal_index_[0], goal_index_[1], 0);
}

// Use A* method for setting priorities
// Critical function: calculate updated potential value of a cell,
//   given its neighbors' values
// Planar-wave update calculation from two lowest neighbors in a 4-grid
// Quadratic approximation to the interpolated value
// No checking of bounds here, this function should be fast
//
#define INVSQRT2 0.707106781
#define BOUNDARY_POTENTIAL (99999)

inline void Astar::update_cell_astar(int h, int w)
{
  // get neighbors
  float u, d, l, r;
  // calculate new potential
  float pot;

  if (h == 0 || w == 0 || (h + 1) == map_height_max_ || (w + 1) == map_width_max_) {
    pot = BOUNDARY_POTENTIAL;
    potarr_[h][w] = pot;
    return;
  }

  l = potarr_[h][w - 1];
  r = potarr_[h][w + 1];
  u = potarr_[h + 1][w];
  d = potarr_[h - 1][w];
  // ROS_INFO("[Update] c: %0.1f  l: %0.1f  r: %0.1f  u: %0.1f  d: %0.1f\n",
  // potarr[n], l, r, u, d);
  // ROS_INFO("[Update] cost of %d: %d\n", n, costarr_[n]);

  // find lowest, and its lowest neighbor
  float ta, tc;
  if (l < r) {
    tc = l;
  } else {
    tc = r;
  }
  if (u < d) {
    ta = u;
  } else {
    ta = d;
  }
  // do planar wave update
  if (costarr_[h][w] < COST_OBS - 1) {              // don't propagate into obstacles
    float hf = static_cast<float>(costarr_[h][w]);  // traversability factor
    float dc = tc - ta;                             // relative cost between ta,tc
    if (dc < 0) {                                   // ta is lowest
      dc = -dc;
      ta = tc;
    }

    if (dc >= hf) {  // if too large, use ta-only update
      pot = ta + hf;
      //      std::cout << "update_cell_astar1 pot= " <<pot<< std::endl;

    } else {  // two-neighbor interpolation update
      // use quadratic approximation
      // might speed this up through table lookup, but still have to
      //   do the divide
      float d = dc / hf;
      float v = -0.2301 * d * d + 0.5307 * d + 0.7040;
      pot = ta + hf * v;
      //      std::cout << "update_cell_astar2 pot= " <<pot<< std::endl;
    }

    // ROS_INFO("[Update] new pot: %d\n", costarr_[n]);

    // now add affected neighbors to priority blocks
    if (pot < potarr_[h][w]) {
      float le = INVSQRT2 * static_cast<float>(costarr_[h][w - 1]);
      float re = INVSQRT2 * static_cast<float>(costarr_[h][w + 1]);
      float ue = INVSQRT2 * static_cast<float>(costarr_[h + 1][w]);
      float de = INVSQRT2 * static_cast<float>(costarr_[h - 1][w]);

      // calculate distance
      int x = h;
      int y = w;
      float dist =
          hypot(x - start_index_[0], y - start_index_[1]) * static_cast<float>(COST_NEUTRAL);

      potarr_[h][w] = pot;
      //      std::cout << "update_cell_astar:h: " <<h<<"w:"<<w<<"pot =
      //      :"<<potarr_[h][w]<<std::endl;

      pot += dist;
      if (pot < curT) {  // low-cost buffer block
        if ((l > pot + le) && (costarr_[h][w - 1] < COST_OBS - 1)) {
          push_next(h, w - 1);
        }
        if ((r > pot + re) && (costarr_[h][w + 1] < COST_OBS - 1)) {
          push_next(h, w + 1);
        }
        if ((u > pot + ue) && (costarr_[h + 1][w] < COST_OBS - 1)) {
          push_next(h + 1, w);
        }
        if ((d > pot + de) && (costarr_[h - 1][w] < COST_OBS - 1)) {
          push_next(h - 1, w);
        }
      } else {
        if (l > pot + le) {
          push_over(h, w - 1);
        }
        if (r > pot + re) {
          push_over(h, w + 1);
        }
        if (u > pot + ue) {
          push_over(h + 1, w);
        }
        if (d > pot + de) {
          push_over(h - 1, w);
        }
      }
    }
  }
}

bool Astar::calculate_potential_map(int cycles)
{
  int nwv = 0;    // max priority block size
  int nc = 0;     // number of cells put into priority blocks
  int cycle = 0;  // which cycle we're on

  // set initial threshold, based on distance
  float dist = hypot(goal_index_[0] - start_index_[0], goal_index_[1] - start_index_[1]) *
               static_cast<float>(COST_NEUTRAL);
  curT = dist + curT;

  // do main cycle
  for (; cycle < cycles; cycle++) {     // go for this many cycles, unless interrupted
    if (curpe_ == 0 && nextpe_ == 0) {  // priority blocks empty
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "priority blocks empty");
      break;
    }
    // stats
    nc += curpe_;
    if (curpe_ > nwv) {
      nwv = curpe_;
    }

    // reset pending flags on current priority buffer
    int ** pb = curp_;
    int i = curpe_;
    while (i-- > 0) {
      pending_[pb[i][0]][pb[i][1]] = false;
    }

    // process current priority buffer
    pb = curp_;
    i = curpe_;
    while (i-- > 0) {
      update_cell_astar(pb[i][0], pb[i][1]);
    }

    // swap priority blocks curP <=> nextP
    curpe_ = nextpe_;
    nextpe_ = 0;
    pb = curp_;  // swap buffers
    curp_ = nextp_;
    nextp_ = pb;

    // see if we're done with this priority level
    if (curpe_ == 0) {
      curT += 2 * COST_NEUTRAL;  // increment priority threshold
      curpe_ = overpe_;          // set current to overflow block
      overpe_ = 0;
      pb = curp_;  // swap buffers
      curp_ = overp_;
      overp_ = pb;
    }

    // check if we've hit the Start cell
    if (potarr_[start_index_[0]][start_index_[1]] < POT_HIGH) {
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"),
          "update pot map done, got start & goal point in pot map.");
      break;
    }
  }

  last_path_cost_ = potarr_[start_index_[0]][start_index_[1]];

  if (potarr_[start_index_[0]][start_index_[1]] < POT_HIGH) {
    return true;  // finished up here}
  } else {
    return false;
  }
}

// get path with gradient function.
int Astar::calc_path(int cycles)
{
  // check path arrays
  int n = cycles;

  // TODO: the condition should be removed, because it causes the pathx is not arased.
  //  the old path will be added to the current path, confirm it with jiong
  // if (npathbuf_ < n) {
  npathbuf_ = n;
  if (!pathx_.empty()) {
    pathx_.erase(pathx_.begin(), pathx_.end());
  }
  if (!pathy_.empty()) {
    pathy_.erase(pathy_.begin(), pathy_.end());
  }
  //}

  // set up start position at cell
  // st is always upper left corner for 4-point bilinear interpolation
  int start_h = start_index_[0];
  int start_w = start_index_[1];

  // set up offset
  float dx = 0;
  float dy = 0;
  npath_ = 0;
  int nearest_h;
  int nearest_w;

  // go for <n> cycles at most
  for (int i = 0; i < n; i++) {
    // check if near goal
    nearest_h = std::max(0, std::min(map_height_max_ - 1, start_h + static_cast<int>(round(dy))));
    nearest_w = std::max(0, std::min(map_width_max_ - 1, start_w + static_cast<int>(round(dx))));

    if (potarr_[nearest_h][nearest_w] < COST_NEUTRAL) {
      pathx_.push_back(static_cast<float>(goal_index_[1]));
      pathy_.push_back(static_cast<float>(goal_index_[0]));

      printf("calculate path done Pot: %0.1f   pos: %0.1f,%0.1f\n", potarr_[start_h][start_w],
          pathx_[npath_], pathy_[npath_]);

      return ++npath_;  // done!
    }

    if (start_h == 0 || start_h > map_height_max_ - 1 || start_w == 0 ||
        start_w > map_width_max_ - 1) {
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "Path out of bounds");
      return 0;
    }

    // add to path
    pathx_.push_back(start_w + dx);
    pathy_.push_back(start_h + dy);
    npath_++;

    /*
          bool oscillation_detected = false;
          if (npath_ > 2 &&
            pathx_[npath_ - 1] == pathx_[npath_ - 3] &&
            pathy_[npath_ - 1] == pathy_[npath_ - 3])
          {
            RCLCPP_DEBUG(
              rclcpp::get_logger("rclcpp"),
              "[PathCalc] oscillation detected, attempting fix.");
            oscillation_detected = true;
          }
    */

    // int stcnx = stc + nx;
    // int stcpx = stc - nx;

    // check for potentials at eight positions near cell
    if (potarr_[start_h][start_w] >= POT_HIGH || potarr_[start_h][start_w - 1] >= POT_HIGH ||
        potarr_[start_h][start_w + 1] >= POT_HIGH ||
        potarr_[start_h - 1][start_w - 1] >= POT_HIGH ||
        potarr_[start_h - 1][start_w + 1] >= POT_HIGH ||
        potarr_[start_h - 1][start_w] >= POT_HIGH || potarr_[start_h + 1][start_w] >= POT_HIGH ||
        potarr_[start_h + 1][start_w - 1] >= POT_HIGH ||
        potarr_[start_h + 1][start_w + 1] >= POT_HIGH) {
      RCLCPP_INFO(rclcpp::get_logger("nav_planner"),
          "[Path] Pot fn boundary, following grid (%0.1f/%d)", potarr_[start_h][start_w], npath_);

      // check eight neighbors to find the lowest
      int minc_h = start_h;
      int minc_w = start_w;

      int minp = potarr_[start_h][start_w];
      int st_h = start_h - 1;
      int st_w = start_w - 1;

      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_w = st_w + 1;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_w = st_w + 1;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_h = start_h;
      st_w = start_w - 1;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_w = start_w + 1;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_h = start_h + 1;
      st_w = start_w - 1;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_w++;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      st_w++;
      if (potarr_[st_h][st_w] < minp) {
        minp = potarr_[st_h][st_w];
        minc_h = st_h;
        minc_w = st_w;
      }
      start_h = minc_h;
      start_w = minc_w;
      dx = 0;
      dy = 0;

      RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "[Path] Pot: %0.1f  pos: %0.1f,%0.1f",
          potarr_[st_h][st_w], pathx_[npath_ - 1], pathy_[npath_ - 1]);

      if (potarr_[start_h][start_w] >= POT_HIGH) {
        RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "[calc_path] No path found, high potential");
        return 0;
      }
    } else {  // have a good gradient here
      // get grad at four positions near cell
      grad_cell(start_h, start_w);
      grad_cell(start_h, start_w + 1);
      grad_cell(start_h + 1, start_w);
      grad_cell(start_h + 1, start_w + 1);

      // get interpolated gradient
      float x1 = (1.0 - dx) * gradx_[start_h][start_w] + dx * gradx_[start_h][start_w + 1];
      float x2 = (1.0 - dx) * gradx_[start_h + 1][start_w] + dx * gradx_[start_h + 1][start_w + 1];
      float x = (1.0 - dy) * x1 + dy * x2;  // interpolated x
      float y1 = (1.0 - dx) * grady_[start_h][start_w] + dx * grady_[start_h][start_w];
      float y2 = (1.0 - dx) * grady_[start_h + 1][start_w] + dx * grady_[start_h + 1][start_w + 1];
      float y = (1.0 - dy) * y1 + dy * y2;  // interpolated y

#if 0
      // show gradients
      RCLCPP_INFO(
        rclcpp::get_logger("nav_planner"),
          "[Path] %0.2f,%0.2f  %0.2f,%0.2f  %0.2f,%0.2f  %0.2f,%0.2f; final x=%.3f, y=%.3f\n",
          gradx[start_h][start_w],
          grady[start_h][start_w],
          gradx[start_h][start_w+1],
          grady[start_h][start_w+1],
          gradx[start_h+1][start_w],
          grady[start_h+1][start_w],
          gradx[start_h+1][start_w+1],
          grady[start_h+1][start_w+1],
          x,
          y);
#endif

      // check for zero gradient, failed
      if (x == 0.0 && y == 0.0) {
        RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "error: [calc_path] Zero gradient");
        return 0;
      }

      // move in the right direction
      float ss = path_step_ / hypot(x, y);
      dx += x * ss;
      dy += y * ss;

      // check for overflow
      if (dx > 1.0) {
        start_w++;
        dx -= 1.0;
      }
      if (dx < -1.0) {
        start_w--;
        dx += 1.0;
      }
      if (dy > 1.0) {
        start_h++;
        dy -= 1.0;
      }
      if (dy < -1.0) {
        start_h--;
        dy += 1.0;
      }
    }

    // RCLCPP_INFO(rclcpp::get_logger("nav_planner"),
    //    "[Path] Pot: %0.1f  grad: %0.1f,%0.1f  pos: %0.1f,%0.1f\n",
    //    potarr_[start_h][start_w], x, y, pathx_[npath_-1], pathy_[npath_-1]);
    printf("calculate path Pot: %0.1f   pos: %0.1f,%0.1f\n", potarr_[start_h][start_w],
        pathx_[npath_ - 1], pathy_[npath_ - 1]);
  }

  RCLCPP_INFO(rclcpp::get_logger("nav_planner"), "[calc_path] No path found, path too long");
  return 0;  // out of cycles, return failure
}

// calculate gradient at a cell
// positive value are to the right and down
float Astar::grad_cell(int h, int w)
{
  if (gradx_[h][w] + grady_[h][w] > 0.0) {  // check this cell if been updated.
    return 1.0;
  }

  if (h == 0 || h > map_height_max_ - 1 || w == 0 || w > map_width_max_ - 1) {
    // would be out of bounds
    return 0.0;
  }

  float cv = potarr_[h][w];
  float dx = 0.0;
  float dy = 0.0;

  // check for in an obstacle
  if (cv >= POT_HIGH) {
    if (potarr_[h][w - 1] < POT_HIGH) {
      dx = -COST_OBS;
    } else if (potarr_[h][w + 1] < POT_HIGH) {
      dx = COST_OBS;
    }
    if (potarr_[h - 1][w] < POT_HIGH) {
      dy = -COST_OBS;
    } else if (potarr_[h + 1][w] < POT_HIGH) {
      dy = COST_OBS;
    }
  } else {  // not in an obstacle
    // dx calc, average to sides
    if (potarr_[h][w - 1] < POT_HIGH) {
      dx += potarr_[h][w - 1] - cv;
    }
    if (potarr_[h][w + 1] < POT_HIGH) {
      dx += cv - potarr_[h][w + 1];
    }

    // dy calc, average to sides
    if (potarr_[h - 1][w] < POT_HIGH) {
      dy += potarr_[h - 1][w] - cv;
    }
    if (potarr_[h + 1][w] < POT_HIGH) {
      dy += cv - potarr_[h + 1][w];
    }
  }
  // normalize
  float norm = hypot(dx, dy);
  if (norm > 0) {
    norm = 1.0 / norm;
    gradx_[h][w] = norm * dx;
    grady_[h][w] = norm * dy;
  }
  return norm;
}

void Astar::get_pot_path(std::vector<float> & path_h, std::vector<float> & path_w)
{
  // clear old path
  if (!path_h.empty()) {
    path_h.erase(path_h.begin(), path_h.end());
  }
  if (!path_w.empty()) {
    path_w.erase(path_w.begin(), path_w.end());
  }

  for (auto it = 0; it < npath_; it++) {
    path_h.push_back(pathy_[it]);
    path_w.push_back(pathx_[it]);
  }
}

/*************************** narrow function *******************************/
void Astar::set_narrow_info(const std::vector<narrow_info> list)
{
  if (narrow_list_.size()) {
    narrow_list_.erase(narrow_list_.begin(), narrow_list_.end());
  }

  if (list.size() > 0) {
    for (auto start = list.begin(); start != list.end(); start++) {
      narrow_list_.push_back(*start);
    }
    have_narrow_area_ = true;
  }
  uint32_t len = narrow_list_.size();
  for (uint32_t i = 0; i < len; i++) {
    narrow_info info = narrow_list_[i];
    RCLCPP_INFO(rclcpp::get_logger("nav_planner"),
        "narrow p1(%f,%f),p2(%f,%f),area(%f,%f,%f,%f,%f,%f,%f,%f)", info.marked_point1->x,
        info.marked_point1->y, info.marked_point2->x, info.marked_point2->y, info.area.point1_x,
        info.area.point1_y, info.area.point2_x, info.area.point2_y, info.area.point3_x,
        info.area.point3_y, info.area.point4_x, info.area.point4_y);
  }
}

void Astar::debug_plot_costmap(cv::Mat * image, int image_h, int image_w, int pixel, uint8_t cost)
{
  int start_h = image_h;
  int start_w = image_w;
  Rect rec;

  rec = cv::Rect(
      cv::Point(image_h + 1, image_w + 1), cv::Point(image_h + pixel - 1, image_w + pixel - 1));
  std::vector<Point> contour;
  contour.push_back(rec.tl());
  contour.push_back(Point(rec.tl().x + rec.width, rec.tl().y));
  contour.push_back(Point(rec.tl().x + rec.width, rec.tl().y + rec.height));
  contour.push_back(Point(rec.tl().x, rec.tl().y + rec.height));

  Scalar line_color_black = Scalar(0, 0, 0);
  Point ss(start_h, start_w);
  Point ee(start_h, start_w + pixel);
  line(*image, ss, ee, line_color_black, 1, 8);

  Point e2(start_h + pixel, start_w);
  line(*image, ss, e2, line_color_black, 1, 8);
  cv::fillConvexPoly(*image, contour, cv::Scalar(0, cost, cost));
}

void Astar::debug_plot_path(cv::Mat * image,
    std::vector<float> & pathx,
    std::vector<float> & pathy,
    int path_len,
    int pixel)
{
  int i;
  Scalar green = Scalar(0, 255, 0);  // BGR

  for (i = 0; i < path_len - 1; i++) {
    // Point ss(std::round(pathx[i])*pixel, std::round(pathy[i])*pixel);
    Point ss(pathx[i] * pixel, pathy[i] * pixel);
    Point ee(pathx[i + 1] * pixel, pathy[i + 1] * pixel);
    line(*image, ss, ee, green, 2, 8);
  }
}

void Astar::debug_narrow_area(cv::Mat * image, int pixel, std::vector<narrow_info> & narrow_list)
{
  Scalar red = Scalar(0, 0, 255);   // BGR
  Scalar blue = Scalar(255, 0, 0);  // BGR
  uint32_t len = narrow_list.size();
  RCLCPP_DEBUG(rclcpp::get_logger("nav_planner"), "Draw narrow area(%d)", len);
  for (uint32_t i = 0; i < len; i++) {
    narrow_info info = narrow_list[i];
    point_2d marked_point1 = *(info.marked_point1);
    point_2d marked_point2 = *(info.marked_point2);
    narrow_area area = info.area;

    // draw narrow path
    Point p1(marked_point1.x * pixel, marked_point1.y * pixel);
    Point p2(marked_point2.x * pixel, marked_point2.y * pixel);
    line(*image, p1, p2, blue, 1, 8);

    // draw narrow area
    Point np1(area.point1_x * pixel, area.point1_y * pixel);
    Point np2(area.point2_x * pixel, area.point2_y * pixel);
    Point np3(area.point3_x * pixel, area.point3_y * pixel);
    Point np4(area.point4_x * pixel, area.point4_y * pixel);

    line(*image, np1, np2, red, 1, 8);
    line(*image, np2, np3, red, 1, 8);
    line(*image, np3, np4, red, 1, 8);
    line(*image, np4, np1, red, 1, 8);
  }
}

/* smooth for path */

void Astar::path_smooth(std::vector<float> & path_x, std::vector<float> & path_y)
{
  std::vector<float> path_x_result;
  std::vector<float> path_y_result;
  unsigned int i = 0;
  double angle = 0.0;

  if (path_x.size() < 3)
    return;

  path_x_result.push_back(path_x[0]);
  path_y_result.push_back(path_y[0]);

  for (i = 1; i < path_x.size() - 1; i++) {
    angle = this->get_path_angle(path_x[i + 1] - path_x[i], path_y[i + 1] - path_y[i],
        path_x[i - 1] - path_x[i], path_y[i - 1] - path_y[i]);
    // remove angle min than 100 points
    if (angle >= 100) {
      path_x_result.push_back(path_x[i]);
      path_y_result.push_back(path_y[i]);
    }
  }
  path_x_result.push_back(path_x.back());
  path_y_result.push_back(path_y.back());

  // smooth the path again
  path_x.clear();
  path_y.clear();
  path_x.push_back(path_x_result[0]);
  path_y.push_back(path_y_result[0]);
  if (path_x_result.size() < 3)
    return;

  for (i = 1; i < path_x_result.size() - 1; i++) {
    angle = this->get_path_angle(path_x_result[i + 1] - path_x_result[i],
        path_y_result[i + 1] - path_y_result[i], path_x_result[i - 1] - path_x_result[i],
        path_y_result[i - 1] - path_y_result[i]);
    // smooth the angle min 150
    if (angle <= 150) {
      double x = (path_x_result[i + 1] + path_x_result[i - 1]) / 2;
      double y = (path_y_result[i + 1] + path_y_result[i - 1]) / 2;
      path_x.push_back(x);
      path_y.push_back(y);
    } else {
      path_x.push_back(path_x_result[i]);
      path_y.push_back(path_y_result[i]);
    }
  }
  path_x.push_back(path_x_result.back());
  path_y.push_back(path_y_result.back());
}

double Astar::get_path_angle(float x1, float y1, float x2, float y2)
{
  double dot = (x1 * x2) + (y1 * y2);
  double normal_1 = std::sqrt(x1 * x1 + y1 * y1);
  double normal_2 = std::sqrt(x2 * x2 + y2 * y2);
  double angle = 0.0;

  if ((normal_1 * normal_1) == 0.0) {
    std::cout << "get_path_angle error" << std::endl;
    return 0.0;
  }
  angle = acos(dot / (normal_1 * normal_2));
  return (angle * (180 / 3.1416));
}

// check point if in obstacle.
// if return true, the point in obstacle and output the fake point which not in obstacle.
bool Astar::check_point_obstacle(uint16_t point_index[2],
    std::vector<uint16_t> & no_obs_index,
    int step)
{
  int x = point_index[0];
  int y = point_index[1];
  std::vector<int> avai_index;  // available point index
  int i = 0;
  printf("jiong debug check_point_obstacle\n");
  std::array<std::array<int, 8>, 2> index_eight = { { { 1, 1, 0, -1, -1, -1, 0, 1 },
      { 0, 1, 1, 1, 0, -1, -1, -1 } } };

  if (costarr_[x][y] >= (COST_OBS - 1) && step > 0) {
    // point in obstacle
    std::array<int, 8> x_list;
    std::array<int, 8> y_list;
    for (i = 0; i < 8; i++) {
      x_list[i] = x + index_eight[0][i] * step;
      y_list[i] = y + index_eight[1][i] * step;
    }

    int count = 0;

    int pre_x, pre_y, pre_index;
    int present_x, present_y;

    for (i = 0; i < 8; i++) {
      // check node if available
      if (i == 0) {
        pre_x = x_list[7];
        pre_y = y_list[7];
        pre_index = 7;
      } else {
        pre_x = x_list[i - 1];
        pre_y = y_list[i - 1];
        pre_index = i - 1;
      }
      present_x = x_list[i];
      present_y = y_list[i];

      if (present_x < map_height_max_ && present_y < map_width_max_ && pre_x < map_height_max_ &&
          pre_y < map_width_max_) {
        if (costarr_[pre_x][pre_y] >= (COST_OBS - 1) &&
            costarr_[present_x][present_y] < (COST_OBS - 1)) {
          avai_index.push_back(i);
          count = count + 1;
        } else if (costarr_[pre_x][pre_y] < (COST_OBS - 1) &&
                   costarr_[present_x][present_y] >= (COST_OBS - 1)) {
          avai_index.push_back(pre_index);
          count = count + 1;
        }
        if (count == 2) {
          printf("jiong get two valid point \n");
          break;
        }
      } else {
        continue;
      }
    }
    // calculate the best node.
    if (count == 2) {
      no_obs_index.clear();
      no_obs_index.push_back(std::round((x_list[avai_index[0]] + x_list[avai_index[1]]) / 2));
      no_obs_index.push_back(std::round((y_list[avai_index[0]] + y_list[avai_index[1]]) / 2));
      return true;
    } else if (count == 1) {
      no_obs_index.push_back(x_list[avai_index[0]]);
      no_obs_index.push_back(y_list[avai_index[0]]);
      return true;
    }
    printf("jiong get count =%d \n", count);
  }
  return false;
}

}  // namespace navigation_manager
}  // namespace qrb
