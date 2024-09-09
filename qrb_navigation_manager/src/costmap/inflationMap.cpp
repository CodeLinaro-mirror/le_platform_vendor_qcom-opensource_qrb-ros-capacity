/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "inflationMap.h"

#ifndef DEBUG_VIEWER
#define DEBUG_VIEWER
#endif

InflationMap::InflationMap(InflationLayer param, float mapResolutionInput) {
  inflationParam.costScalingFactor = param.costScalingFactor;
  inflationParam.inflationRadius = param.inflationRadius;
  inflationParam.inscribedRadius = param.inscribedRadius;
  inflationParam.inflateUnknown = param.inflateUnknown;

  mapResolution = mapResolutionInput;

  cellInflationRdius =
      (unsigned int)(inflationParam.inflationRadius / mapResolution + 0.5f);

  computeCaches();

  seen = NULL;
  inflationCells.clear();
}

InflationMap::~InflationMap() {
  deleteCaches();

  if (seen != NULL) {
    delete seen;
    seen = NULL;
  }
}

void InflationMap::deleteCaches() {
  if (cachedDistances != NULL) {
    for (unsigned int i = 0; i <= cellInflationRdius + 1; ++i) {
      if (cachedDistances[i])
        delete[] cachedDistances[i];
    }

    if (cachedDistances)
      delete[] cachedDistances;
    cachedDistances = NULL;
  }

  if (cachedCosts != NULL) {
    for (unsigned int i = 0; i <= cellInflationRdius + 1; ++i) {
      if (cachedCosts[i])
        delete[] cachedCosts[i];
    }

    delete[] cachedCosts;
    cachedCosts = NULL;
  }
}

unsigned char InflationMap::computeCost(double distance) {
  unsigned char cost = 0;
  if (distance == 0)
    cost = LETHAL_OBSTACLE;
  else if (distance * mapResolution <= inflationParam.inscribedRadius)
    cost = INSCRIBED_INFLATED_OBSTACLE;
  else {
    // make sure cost falls off by Euclidean distance
    double euclidean_distance = distance * mapResolution;
    double factor = exp(-1.0 * inflationParam.costScalingFactor *
                        (euclidean_distance - inflationParam.inscribedRadius));
    cost = (unsigned char)((INSCRIBED_INFLATED_OBSTACLE - 1) * factor);
  }
  return cost;
}

void InflationMap::computeCaches() {
  if (cellInflationRdius == 0) {
    return;
  }

  cachedCosts = new unsigned char *[cellInflationRdius + 2];
  cachedDistances = new double *[cellInflationRdius + 2];

  for (unsigned int i = 0; i <= cellInflationRdius + 1; ++i) {
    cachedCosts[i] = new unsigned char[cellInflationRdius + 2];
    cachedDistances[i] = new double[cellInflationRdius + 2];
    for (unsigned int j = 0; j <= cellInflationRdius + 1; ++j) {
      cachedDistances[i][j] = hypot(i, j);
      cachedCosts[i][j] = computeCost(cachedDistances[i][j]);
    }
  }
}

void InflationMap::updateCosts(MapInfo &tmp) {
  if (!inflationCells.empty()) {
    printf("ERROR: inflationCells should be zero at the beginning of the "
           "inflation processing!\n");
  }

  // set the visit flag for the map area
  unsigned char *master_array = &(tmp.map.data[0]);
  unsigned int size_x = tmp.mapWidth, size_y = tmp.mapHeight;

  if (seen == NULL) {
    printf("InflationLayer::updateCosts(): seen array is NULL\n");
    seenSize = size_x * size_y;
    seen = new bool[seenSize];
  } else if (seenSize != size_x * size_y) {
    printf("InflationLayer::updateCosts(): seen array size is wrong\n");
    delete[] seen;
    seenSize = size_x * size_y;
    seen = new bool[seenSize];
  }
  memset(seen, false, size_x * size_y * sizeof(bool));

  // Start w/ obstacle area
  int min_i = 0, max_i = tmp.mapWidth - 1;
  int min_j = 0, max_j = tmp.mapHeight - 1;
  std::vector<CellData> &obs_bin = inflationCells[0.0];
  for (int j = min_j; j < max_j; j++) {
    for (int i = min_i; i < max_i; i++) {
      int index = j * tmp.mapWidth + i;
      unsigned char cost = master_array[index];
      if (cost == LETHAL_OBSTACLE || cost == LETHAL_OBSTACLE_OPT) {
        master_array[index] =
            LETHAL_OBSTACLE; // some input map's obstacle value is 100, set it
                             // as 253 for aligment
        obs_bin.push_back(CellData(index, i, j, i, j));
      }
    }
  }

  // Process cells by increasing distance; new cells are appended to the
  // corresponding distance bin, so they can overtake previously inserted but
  // farther away cells
  std::map<double, std::vector<CellData>>::iterator bin;
  for (bin = inflationCells.begin(); bin != inflationCells.end(); ++bin) {
    for (int i = 0; i < bin->second.size(); ++i) {
      // process all cells at distance dist_bin.first
      const CellData &cell = bin->second[i];

      unsigned int index = cell.index_;

      if (index < 0 || index >= size_x * size_y) {
        printf("out of image, index is %d\n", index);
      }

      // ignore if already visited
      if (seen[index]) {
        continue;
      }

      seen[index] = true;

      unsigned int mx = cell.x_;
      unsigned int my = cell.y_;
      unsigned int sx = cell.src_x_;
      unsigned int sy = cell.src_y_;

      // assign the cost associated with the distance from an obstacle to the
      // cell
      unsigned char cost = costLookup(mx, my, sx, sy);
      unsigned char old_cost = master_array[index];
      if (old_cost == NO_INFORMATION &&
          (inflationParam.inflateUnknown
               ? (cost > FREE_SPACE)
               : (cost >= INSCRIBED_INFLATED_OBSTACLE)))
        master_array[index] = cost;
      else
        master_array[index] = std::max(old_cost, cost);

      // attempt to put the neighbors of the current cell onto the inflation
      // list
      if (mx > 0)
        enqueue(index - 1, mx - 1, my, sx, sy);
      if (my > 0)
        enqueue(index - size_x, mx, my - 1, sx, sy);
      if (mx < size_x - 1)
        enqueue(index + 1, mx + 1, my, sx, sy);
      if (my < size_y - 1)
        enqueue(index + size_x, mx, my + 1, sx, sy);
    }
  }

  inflationCells.clear();
}

void InflationMap::updateCostFromInflation(MapInfo &tmp) {
#ifdef DEBUG_VIEWER1
  cv::imshow("beforeInflation", tmp.map);
  cv::waitKey(2);

  cv::imwrite("/home/robot/Desktop/work/inputMap.png", tmp.map);
  // while(1){}
#endif

  // update the cost according to the table
  updateCosts(tmp);

#ifdef DEBUG_VIEWER1
  cv::imshow("afterInflation", tmp.map);
  cv::waitKey(2);
#endif
}
