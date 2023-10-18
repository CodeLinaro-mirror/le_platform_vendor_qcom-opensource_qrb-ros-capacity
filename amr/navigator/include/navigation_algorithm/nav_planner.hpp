/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/* Navigation algorithm used to compute global path.*/

#ifndef NAV2_PLANNER_HPP_
#define NAV2_PLANNER_HPP_

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#include "common/common.hpp"

#include "navigation_algorithm/astar.hpp"


namespace navigator
{

#define COST_NEUTRAL (50)
#define COST_FACTOR (0.8)
#define COST_OBS_ROS 253  // ROS values of 253 are obstacles
#define COST_UNKNOWN_ROS 255  // 255 is unknown cost
#define COST_OBS 254  // 254 for forbidden regions


class NavPlanner
{
public:
        NavPlanner();
        ~NavPlanner();

        void update_global_map();
        std::vector<point_2d> create_plan(const point_2d & start, const point_2d & goal);

private:

        //将map 中的path 转化为实际的path.
        bool make_pathplan(
                const point_2d & start,
                const point_2d & goal, double tolerance,
                std::vector<point_2d>  &path);

        void set_plan_map(void);
        bool world_to_map(double world_x, double world_y, uint16_t &map_x, uint16_t &map_y);
        void map_to_world(uint16_t map_x, uint16_t map_y, double & world_x, double & world_y);
        void clear_plan_map_cell(uint16_t map_x, uint16_t map_y);
        bool is_pose_outofdata(void);
        void init_plan_map(uint32_t map_x_size,uint32_t map_y_size);

        double squared_distance();
        void parse_plan_from_grid(std::vector<uint16_t> path_height,
                        std::vector<uint16_t> path_weight, std::vector<point_2d> &path);


        //astar algorithm
        std::unique_ptr<navigator::Astar> astar_planner_;
        std::vector<int8_t> costmap_;
        uint32_t map_x_size_;
        uint32_t map_y_size_;
        float map_resolution_;

        float path_step;        //path step.
        uint8_t **plan_map_; //path plan map;[][]
        uint16_t        plan_map_y_len_;//plan map

};



}

#endif


