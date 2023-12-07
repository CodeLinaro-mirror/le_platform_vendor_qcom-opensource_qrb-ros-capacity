/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/*Navigation algorithm used to compute global path. */

#ifndef NAV2_ASTAR_HPP_
#define NAV2_ASTAR_HPP_

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

namespace navigator
{

//cost define
#define COST_THRESHOLD (5)   //在加potential之前，用它来筛选通过与否的点。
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
            AstarNode *parent;
            float g_cost;
            float h_cost;
            float f_cost;
            uint16_t x_axis;
            uint16_t y_axis;
            AstarNode(uint16_t x, uint16_t y) :
                parent( NULL ),
                g_cost( 0.0f ),
                h_cost( 0.0f ),
                f_cost( 0.0f ),
                x_axis(x),
                y_axis(y)
            {
            }

    };
    bool get_astar_path(std::vector<uint16_t> &path_x, std::vector<uint16_t> &path_y);
    void set_map_start_goal_vertex(uint16_t *start,uint16_t *goal);
    void set_gridmap(uint8_t ** map,uint16_t map_x,uint16_t map_y);
    void get_gridmap(uint8_t ** map,uint16_t map_x,uint16_t map_y);  //get gridmap.
    uint16_t map_height_max_;
    uint16_t map_width_max_;
    Astar(void);
    ~Astar(void);

private:

    void set_astar_arr(void);
    void init_gridmap(uint8_t **map,uint16_t map_x,uint16_t map_y);
    uint8_t get_next_node_index(uint16_t center_x,uint16_t center_y,uint16_t *x_axis, uint16_t *y_axis);
    int calculate_path_from_node(Astar::AstarNode * node, std::vector<uint16_t> &path_x, std::vector<uint16_t> &path_y);
	void init_sign(uint16_t map_x, uint16_t map_y);
	float get_node_g_cost(uint16_t *node_1_axis,uint16_t *node_2_axis);
	uint16_t sign_node_high_;
    uint8_t **grid_map_;
    uint8_t **node_sign_;  //x,y 坐标对应的值是y*x_axis_max +x;
    uint16_t start_index_[2];
    uint16_t goal_index_[2];

    std::vector<navigator::Astar::AstarNode* > openlist_;
    std::vector<navigator::Astar::AstarNode* > closelist_;

};

bool node_cmp(navigator::Astar::AstarNode *node1,navigator::Astar::AstarNode *node2);

}

#endif


