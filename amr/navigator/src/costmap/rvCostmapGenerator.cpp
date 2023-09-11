/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rvCostmapGenerator.h"

#include "rvCostmapGeneratorImpl.h"

RV_API rvCOSTMAP* rvCOSTMAP_Initialize(const char* root_path)
{
  rvCOSTMAP* pObj = new rvCostmapGeneratorImpl();
  return pObj;
}

RV_API MapInfo rvCOSTMAP_Generator(rvCOSTMAP* pObj, Pose2D& curRobotPose, MapInfo& gridMap,
                                   std::vector<Pointcloud2D>& pointCloud)
{
  return pObj->costmapGenerator(curRobotPose, gridMap, pointCloud);
}

RV_API void rvCOSTMAP_Deinitialize(rvCOSTMAP* pObj)

{
}
