/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rvCostmapGenerator.h"

#include "rvCostmapGeneratorImpl.h"

RV_API rvCOSTMAP *rvCOSTMAP_Initialize(const char *root_path) {
  rvCOSTMAP *pObj = new rvCostmapGeneratorImpl();

  if (!pObj->initialize(root_path)) {
    delete pObj;
    pObj = nullptr;
  }
  return pObj;
}

RV_API MapInfo rvCOSTMAP_Generator(rvCOSTMAP *pObj, Pose2D &curRobotPose,
                                   MapInfo &gridMap,
                                   std::vector<Pointcloud2D> &pointCloud) {
  if (pObj == nullptr) {
    printf("ERROR: pObj is NULL\n");
    while (1) {
    }
  }

  return pObj->costmapGenerator(curRobotPose, gridMap, pointCloud);
}

RV_API void rvCOSTMAP_Deinitialize(rvCOSTMAP *pObj)

{
  if (pObj == nullptr)
    return;

  //// TODO
  pObj->deinitialize();
  if (pObj != NULL)
    pObj = NULL;
}
