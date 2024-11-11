/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAV2_ASTAR_HPP_
#define NAV2_ASTAR_HPP_

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <opencv2/opencv.hpp>

#include "marking_system/narrow_info.hpp"

namespace qrb
{
namespace navigation_manager
{

#ifndef COSTTYPE
#define COSTTYPE unsigned char  // Whatever is used...
#endif

#define COST_NEUTRAL (40)     // default is 50
#define COST_FACTOR (2.6875)  // default is 0.8
#define COST_GRAD (0.7)

#define COST_OBS_ROS 100      // ROS values of 253 are obstacles
#define COST_OBS 254          // 254 for forbidden regions
#define COST_UNKNOWN_ROS 255  // 255 is unknown cost

// cost define
#define COST_THRESHOLD (5)  // Used to filter obstacles in costmap。
#define USE_POTENTIAL       // Used to transfer costmap.

#ifdef USE_POTENTIAL

// potential defs
#define POT_HIGH 1.0e10  // unassigned cell potential
// priority buffers
#define PRIORITYBUFSIZE 10000

#endif

class Astar
{
public:
  enum
  {
    ASTAR_STATE_NOT_INITIALISED,
    ASTAR_STATE_SEARCHING,
    ASTAR_STATE_SUCCEEDED,
    ASTAR_STATE_FAILED,
    ASTAR_STATE_OUT_OF_MEMORY,
    ASTAR_STATE_INVALID
  };

  class AstarNode
  {
  public:
    AstarNode * parent;
    float g_cost;
    float h_cost;
    float f_cost;
    uint16_t x_axis;
    uint16_t y_axis;
    AstarNode(uint16_t x, uint16_t y)
      : parent(NULL), g_cost(0.0f), h_cost(0.0f), f_cost(0.0f), x_axis(x), y_axis(y)
    {
    }
  };
  bool get_astar_path(std::vector<uint16_t> & path_x, std::vector<uint16_t> & path_y);
  bool get_astar_path(std::vector<float> & path_height, std::vector<float> & path_width);
  void set_map_start_goal_vertex(uint16_t * start, uint16_t * goal);
  void set_gridmap(uint8_t ** map, uint16_t map_x, uint16_t map_y);
  void set_narrow_info(const std::vector<narrow_info> list);
  uint16_t map_height_max_;
  uint16_t map_width_max_;
  Astar(void);
  ~Astar(void);

private:
  void set_astar_arr(void);
  void init_gridmap(uint8_t ** map, uint16_t map_x, uint16_t map_y);
  uint8_t
  get_next_node_index(uint16_t center_x, uint16_t center_y, uint16_t * x_axis, uint16_t * y_axis);
  int calculate_path_from_node(Astar::AstarNode * node,
      std::vector<uint16_t> & path_x,
      std::vector<uint16_t> & path_y);
  void init_2d_array(uint16_t map_height, uint16_t map_width);
  float get_node_g_cost(uint16_t * node_1_axis, uint16_t * node_2_axis);

  void init_costmap(void);
  void push_priority(int ** pbuff, int * point_index, int h, int w);
  void init_cost(int h, int w, float v);
  void init_priority_buff(bool keepit);
  void update_cell_astar(int h, int w);
  bool calculate_potential_map(int cycle);
  float grad_cell(int h, int w);
  int calc_path(int cycles);
  void get_pot_path(std::vector<float> & path_h, std::vector<float> & path_w);

  void debug_plot_path(cv::Mat * image,
      std::vector<float> & pathx,
      std::vector<float> & pathy,
      int path_len,
      int pixel);
  void debug_plot_costmap(cv::Mat * image, int image_h, int image_w, int pixel, uint8_t cost);
  void debug_narrow_area(cv::Mat * image, int pixel, std::vector<narrow_info> & narrow_list);

  double get_path_angle(float x1, float y1, float x2, float y2);
  void path_smooth(std::vector<float> & path_x, std::vector<float> & path_y);

  bool check_point_obstacle(uint16_t point_index[2],
      std::vector<uint16_t> & no_obs_index,
      int step);

  uint16_t arr_height_;
  uint8_t ** grid_map_;
  uint8_t ** node_sign_;  // x,y index :y*x_axis_max +x;
  COSTTYPE ** costarr_;   /**< cost array in 2D configuration space */

  float ** potarr_; /**< potential array, navigation function potential */
  bool ** pending_; /**< pending cells during propagation */
  /** block priority buffers */
  int ** pb1_;
  int ** pb2_;
  int ** pb3_;                     /**< storage buffers for priority blocks */
  int **curp_, **nextp_, **overp_; /**< priority buffer block ptrs */
  int curpe_, nextpe_, overpe_;    /**< end points of arrays */
  float curT;                      /**< current threshold */
  float priInc;                    /**< priority threshold increment */
  float last_path_cost_;

  // path
  /**< gradient arrays, size of potential array */
  float ** gradx_;
  float ** grady_;
  std::vector<float> pathx_;  // path width.
  std::vector<float> pathy_;  // path height
  int npath_;                 /**< number of path points */
  int npathbuf_;              /**< size of pathx, pathy buffers */
  float path_step_;           /**< step size for following gradient */

  // narrow
  std::vector<narrow_info> narrow_list_;
  bool have_narrow_area_;

  uint16_t start_index_[2];
  uint16_t goal_index_[2];

  std::vector<navigation_manager::Astar::AstarNode *> openlist_;
  std::vector<navigation_manager::Astar::AstarNode *> closelist_;
};

bool node_cmp(navigation_manager::Astar::AstarNode * node1,
    navigation_manager::Astar::AstarNode * node2);

// narrow area function
bool init_gridmap_narrow_area(uint8_t ** grid_map,
    int map_height_size,
    int map_width_size,
    const std::vector<narrow_info> narrow_list,
    float resolution);
bool check_point_in_narrow_area(const narrow_area & area, point_2d & point);
bool check_path_in_narrow_area(std::vector<float> & pathx,
    std::vector<float> & pathy,
    const std::vector<narrow_info> narrow_list);
}  // namespace navigation_manager
}  // namespace qrb

#endif
