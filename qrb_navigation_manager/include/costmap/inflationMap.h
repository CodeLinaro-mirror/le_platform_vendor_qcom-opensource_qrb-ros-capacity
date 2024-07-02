/*
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  Author: Eitan Marder-Eppstein
 *         David V. Lu!!
 *
​​​​​ *  Changes from Qualcomm Innovation Center are provided under the following license:
 *  Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 *  SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef INFLATION_MAP_H
#define INFLATION_MAP_H

#include "type.h"

class CellData
{
public:
  /**
   * @brief  Constructor for a CellData objects
   * @param  i The index of the cell in the cost map
   * @param  x The x coordinate of the cell in the cost map
   * @param  y The y coordinate of the cell in the cost map
   * @param  sx The x coordinate of the closest obstacle cell in the costmap
   * @param  sy The y coordinate of the closest obstacle cell in the costmap
   * @return
   */
  CellData(double i, unsigned int x, unsigned int y, unsigned int sx, unsigned int sy)
    : index_(i), x_(x), y_(y), src_x_(sx), src_y_(sy)
  {
  }
  unsigned int index_;
  unsigned int x_, y_;
  unsigned int src_x_, src_y_;
};

class InflationMap
{
public:
  InflationMap(InflationLayer inflationParam, float mapResolutionInput);

  ~InflationMap();

  void updateCostFromInflation(MapInfo& tmp);
  void computeCaches();
  void deleteCaches();

protected:
  unsigned char computeCost(double distance);

  void updateCosts(MapInfo& tmp);

private:
  InflationLayer inflationParam;
  float mapResolution;

  // look up table
  unsigned char** cachedCosts;
  double** cachedDistances;

  std::map<double, std::vector<CellData> > inflationCells;

  bool* seen;
  unsigned int seenSize;
  unsigned int cellInflationRdius;

  /**
   * @brief  Lookup pre-computed costs
   * @param mx The x coordinate of the current cell
   * @param my The y coordinate of the current cell
   * @param src_x The x coordinate of the source cell
   * @param src_y The y coordinate of the source cell
   * @return
   */
  inline unsigned char costLookup(int mx, int my, int src_x, int src_y)
  {
    unsigned int dx = abs(mx - src_x);
    unsigned int dy = abs(my - src_y);
    return cachedCosts[dx][dy];
  }

  /**
   * @brief  Lookup pre-computed distances
   * @param mx The x coordinate of the current cell
   * @param my The y coordinate of the current cell
   * @param src_x The x coordinate of the source cell
   * @param src_y The y coordinate of the source cell
   * @return
   */
  inline double distanceLookup(int mx, int my, int src_x, int src_y)
  {
    unsigned int dx = abs(mx - src_x);
    unsigned int dy = abs(my - src_y);

    return cachedDistances[dx][dy];
  }

  /**
   * @brief  Given an index of a cell in the costmap, place it into a list pending for obstacle
   * inflation
   * @param  grid The costmap
   * @param  index The index of the cell
   * @param  mx The x coordinate of the cell (can be computed from the index, but saves time to
   * store it)
   * @param  my The y coordinate of the cell (can be computed from the index, but saves time to
   * store it)
   * @param  src_x The x index of the obstacle point inflation started at
   * @param  src_y The y index of the obstacle point inflation started at
   */
  inline void enqueue(unsigned int index, unsigned int mx, unsigned int my, unsigned int src_x,
                      unsigned int src_y)
  {
    if (!seen[index]) {
      // we compute our distance table one cell further than the inflation radius dictates so we can
      // make the check below
      double distance = distanceLookup(mx, my, src_x, src_y);

      // we only want to put the cell in the list if it is within the inflation radius of the
      // obstacle point
      if (distance > cellInflationRdius)
        return;

      // push the cell data onto the inflation list and mark
      inflationCells[distance].push_back(CellData(index, mx, my, src_x, src_y));
    }
  }
};

#endif
