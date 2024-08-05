/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAV2_PLANNER_HPP_
#define NAV2_PLANNER_HPP_

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#include "common/common.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/buffer.h"
#include "navigation_algorithm/astar.hpp"
#include "marking_system/narrow_info.hpp"
#include "nav2_util/costmap.hpp"

namespace qrb
{
namespace navigation_manager
{

//Implement the conversion between World and Map,
//including the conversion of starting and ending points, as well as path conversion.
class NavPlanner
{
public:
        NavPlanner(const std::shared_ptr<tf2_ros::Buffer> & tf = nullptr);
        ~NavPlanner();

        void update_global_map(nav_msgs::msg::OccupancyGrid& global_map);
        void update_narrow_area(std::vector<narrow_info> &narr_list);

        std::vector<point_2d> create_plan(const point_2d & start, const point_2d & goal);

private:

        //Convert the path in the map into the actual path
        bool make_pathplan(
                const point_2d & start,
                const point_2d & goal, double tolerance,
                std::vector<point_2d>  &path);

        //void smooth_path(const geometry_msgs::msg::Pose & goal,nav_msgs::msg::Path & plan);
        void set_plan_map(void);
        bool world_to_map(double world_x, double world_y, uint16_t &map_x, uint16_t &map_y);
        void map_to_world(uint16_t map_x, uint16_t map_y, double & world_x, double & world_y);
        void map_to_world(float map_x, float map_y, double & world_x, double & world_y);
        void clear_plan_map_cell(uint16_t map_x, uint16_t map_y);
        bool is_pose_outofdata(void);
        void init_plan_map(uint32_t map_x_size,uint32_t map_y_size);

        double squared_distance(geometry_msgs::msg::Pose pose1,geometry_msgs::msg::Pose pose2);
        void parse_plan_from_grid(std::vector<uint16_t> path_height,
                        std::vector<uint16_t> path_weight, std::vector<point_2d> &path);
        void parse_plan_from_grid(std::vector<float> path_height,
             std::vector<float> path_weight, std::vector<point_2d> &path);


        //astar algorithm
        std::unique_ptr<navigation_manager::Astar> astar_planner_;
        // TF buffer
        std::shared_ptr<tf2_ros::Buffer> tf_;
        //global map
        //nav_msgs::msg::OccupancyGrid global_map_;
        std::vector<int8_t> costmap_;
        uint32_t map_x_size_;
        uint32_t map_y_size_;
        float map_resolution_;

        float path_step;        //path step.
        uint8_t **plan_map_; //path plan map;[][]
        uint16_t        plan_map_y_len_;//plan map line count
};

}  // namespace navigation_manager
}  // namespace qrb
#endif


