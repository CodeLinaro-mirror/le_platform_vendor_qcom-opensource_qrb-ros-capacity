/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "CostMap2DROS.h"

void CostMap2DROS::conversionTableGeneration()
{
}

bool CostMap2DROS::initParameter(std::string path)
{
  return true;
}

void CostMap2DROS::costmapPublisher()
{
}

bool CostMap2DROS::trasformLaser2Pointcloud(const std::vector<ObstacleData>& laserDataVector,
                                            std::vector<Pointcloud2D>& pointCloud)
{
  return true;
}

bool CostMap2DROS::transform2MapInfo(StaticData& staticData,
                                     MapInfo& gridMap)
{
  return true;
}

void CostMap2DROS::costmapGenerationCallback()
{
}

