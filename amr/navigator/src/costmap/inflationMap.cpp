/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "inflationMap.h"

#ifndef DEBUG_VIEWER
#define DEBUG_VIEWER
#endif

InflationMap::InflationMap(InflationLayer param, float mapResolutionInput)
{
}

InflationMap::~InflationMap()
{
}

void InflationMap::deleteCaches()
{
}

unsigned char InflationMap::computeCost(double distance)
{
  unsigned char cost = 0;
  return cost;
}

void InflationMap::computeCaches()
{
}

void InflationMap::updateCosts(MapInfo& tmp)
{
}

void InflationMap::updateCostFromInflation(MapInfo& tmp)
{
}
