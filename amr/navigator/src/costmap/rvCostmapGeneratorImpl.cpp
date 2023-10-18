/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rvCostmapGeneratorImpl.h"

#include <fstream>

bool rvCostmapGeneratorImpl::initialize(const char* root_path)
{
  return false;
}

MapInfo rvCostmapGeneratorImpl::costmapGenerator(Pose2D& curRobotPose, MapInfo& gridMap,
                                                 std::vector<Pointcloud2D>& pointCloud)
{
  MapInfo tmp;
  return tmp;
}

void rvCostmapGeneratorImpl::deinitialize()
{
}
