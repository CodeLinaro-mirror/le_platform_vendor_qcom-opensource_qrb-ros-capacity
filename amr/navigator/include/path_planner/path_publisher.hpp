/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_PATH_PUBLISHER
#define NAVIGATOR_PATH_PUBLISHER

#include "common/common.hpp"
#include <vector>
#include <string>


namespace navigator
{

class PathPublisher
{

public:

PathPublisher();

void publish_global_path(const std::vector<point_2d>& point_list, double& origin_x, double& origin_y);
void publish_local_path(const std::vector<point_2d>& point_list, double& origin_x, double& origin_y);
~PathPublisher();

private:


};

}

#endif