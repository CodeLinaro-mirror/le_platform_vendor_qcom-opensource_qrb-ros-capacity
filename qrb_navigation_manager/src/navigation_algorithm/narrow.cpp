/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include <vector>
#include <algorithm>
#include <opencv2/opencv.hpp>
#include <stdio.h>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "navigation_algorithm/astar.hpp"
#include "navigation_algorithm/nav_planner.hpp"
#include "marking_system/narrow_info.hpp"

namespace qrb
{
namespace navigation_manager
{

#define NARROW_COST (100)  // Mark all cost values in the arrow area as this cost value.
#define MAX_NARROW (100)   // The maximum length of a narrow area is defined as 500 points.

// Function 1 marks narrow areas in the map with specific cost values.
// Function: Path traversal, setting the path passing through narrow areas as a straight line.
// Function 2, traverse whether the path is in a narrow area.

// Update the cost value of the arrow section in the map to a specific cost.
bool init_gridmap_narrow_area(uint8_t** grid_map, int map_height_size, int map_width_size,
                              const std::vector<narrow_info> narrow_list, float resolution)
{
  float R[2][2] = { 0.0, 0.0, 0.0, 0.0 };
  double t[2];
  cv::Point p;

  if (grid_map == NULL)
    return false;

  if (narrow_list.size() == 0)
    return true;

  for (int i = 0; i < narrow_list.size(); i++) {
    // Obtain the current narrow area
    narrow_info narrow = narrow_list[i];

    // The p1 point serves as the origin, so the translation amount is the corresponding coordinate
    t[0] = narrow.area.point1_x;  // x represents width
    t[1] = narrow.area.point1_y;  // y represents high
    // Calculate the rotation angle by calculating the slope between the second and first points.
    double delta_x = narrow.area.point2_x - narrow.area.point1_x;
    double delta_y = narrow.area.point2_y - narrow.area.point1_y;
    if (delta_x == 0.0 || delta_y == 0.0) {  // There is no offset in the coordinates.
      continue;
    } else {
      double theta = std::atan(delta_y / delta_x);
      R[0][0] = std::cos(theta);
      R[1][1] = R[0][0];
      R[1][0] = std::sin(theta);
      R[0][1] = -R[1][0];
    }
    printf("narraw debug R00=%f R01=%f,R10 =%f ,R11=%f\n", R[0][0], R[0][1], R[1][0], R[1][1]);

    // Calculate the length and width of the rectangular area
    double weight = hypot(delta_x, delta_y);  // p1 & p2

    double height = hypot(narrow.area.point4_x - narrow.area.point1_x,
                          narrow.area.point4_x - narrow.area.point1_x);
    // Mark the corresponding points as specific cost values, rasterize them through resolution,
    // and round them to the nearest whole number.
    for (double i = 0; i < height; i = i + resolution) {
      for (double j = 0; j < weight; j = j + resolution) {
        double x_n = j;
        double y_n = i;
        double x_p1 = R[0][0] * x_n + R[0][1] * y_n + t[0];
        double y_p1 = R[1][0] * x_n + R[1][1] * y_n + t[1];
        int grid_x = std::round(x_p1);  // width
        int grid_y = std::round(y_p1);  // high

        // write data
        // printf("narraw debug x_n =%f,y_n =%f \n",x_n,y_n);
        if (grid_y < map_height_size && grid_x < map_width_size && grid_y > 0 && grid_x > 0) {
          // Divide the cost value equally through a gradient
          double half_weight = weight * 0.5;
          char narrow_cost = 0;
          float slope = NARROW_COST / half_weight;
          if (x_n < half_weight) {
            narrow_cost = round(NARROW_COST - slope * x_n);
          } else {
            narrow_cost = round(slope * (x_n - half_weight));
          }
          if (grid_map[grid_y][grid_x] > narrow_cost) {
            grid_map[grid_y][grid_x] = narrow_cost;
            printf("narraw debug grid_y =%d,grid_x =%d, cost=%d \n", grid_y, grid_x, narrow_cost);
          }
        }
      }
    }
  }

  return true;
}

// The function determines whether the path has passed through a narrow area.
bool check_path_in_narrow_area(std::vector<float>& pathx, std::vector<float>& pathy,
                               const std::vector<narrow_info> narrow_list)
{
  narrow_area narr_area;
  point_2d point;
  auto path_len = pathx.size();
  std::vector<float> x;
  std::vector<float> y;
  int out_narr_index = 0;

  if (pathx.size() == 0 || pathy.size() != pathx.size() || narrow_list.size() == 0)
    return false;

  point.x = pathx[0];
  point.y = pathy[0];
  for (int i = 0; i < path_len; i++) {
    point.x = pathx[i];
    point.y = pathy[i];
    for (auto narr = narrow_list.begin(); narr != narrow_list.end(); narr++) {
      narr_area = narr->area;
      // Determine if the current point is within the arrow area
      if (check_point_in_narrow_area(narr_area, point)) {
        // The current path is in a narrow area.
        int check = MAX_NARROW;
        point_2d p1 = point;
        int present_path_index = i + 1;
        point_2d p2;
        printf("check_path_in_narrow_area  present_path_index =%d \n", present_path_index);

        while (check > 0 && present_path_index < path_len) {
          // Identify the point that exits from the current narrow area.
          p2.x = pathx[present_path_index];
          p2.y = pathy[present_path_index];
          if (check_point_in_narrow_area(narr_area, p2)) {
            present_path_index++;
            check--;
            continue;
          } else
            // The path exhibits oscillations, and it is not enough to judge only one point.
            // It is necessary to judge a few more points forward
            out_narr_index = 0;
          point_2d p2_continue;
          bool is_oscillate = false;
          while (out_narr_index < 40) {
            out_narr_index = out_narr_index + 1;
            p2_continue.x = pathx[out_narr_index + present_path_index];
            p2_continue.y = pathy[out_narr_index + present_path_index];
            if (check_point_in_narrow_area(narr_area, p2_continue)) {  // In a narrow area
              is_oscillate = true;
              break;
            }
            out_narr_index = out_narr_index + 1;
            if (out_narr_index + present_path_index >= path_len)
              break;
          }
          if (true == is_oscillate) {  // There is oscillation, continue to search for the point
            continue;
          } else {  // No oscillation, find the point of origin
            break;
          }
        }
        // Determine if it is out of range
        if (check == 0 || present_path_index >= path_len) {
          printf("check_path_in_narrow_area  narrow path error\n");
          // No additional processing is required. I can't get out of the area.
        } else {  // If it does not exceed the range, connect the current path with two vertices.
          // Determine the connection method between two points and push the connection point into
          // the xy vector. Determine the validity of the current two vertices
          point_2d marked_point1 = *narr->marked_point1;
          point_2d marked_point2 = *narr->marked_point2;
          if (check_point_in_narrow_area(narr_area, marked_point1) &&
              check_point_in_narrow_area(narr_area, marked_point2)) {
            printf("narrow astar : add marked_point1 in path\n");
            // Calculate the distance between the entry and exit points and two points.
            float dist_1 = hypot(marked_point1.x - p2.x, marked_point1.y - p2.y);
            float dist_2 = hypot(marked_point2.x - p2.x, marked_point2.y - p2.y);
            // Add p1 to path
            x.push_back(p1.x);
            y.push_back(p1.y);
            if (dist_1 > dist_2) {  // Point 2 is close to point p2, and point 1 is close to point
                                    // p1
              x.push_back(marked_point1.x);
              y.push_back(marked_point1.y);
              x.push_back(marked_point2.x);
              y.push_back(marked_point2.y);
            } else {  // Point 2 is close to point p1, and point 1 is close to point p2
              x.push_back(marked_point2.x);
              y.push_back(marked_point2.y);
              x.push_back(marked_point1.x);
              y.push_back(marked_point1.y);
            }
            // x.push_back(p2.x);
            // y.push_back(p2.y);
          } else {
            printf("error: check_path_in_narrow_area  marked_point1 out of narrow area\n");
          }
          printf("check_path_in_narrow_area  present_path_index =%d \n", present_path_index);
          // Remember to update the path length in Astar.
        }
        i = present_path_index;
        // If there is no overlap in the narrow area,
        // jump out of the narrow search and continue with the remaining path processing
        break;
      }
    }
    point.x = pathx[i];
    point.y = pathy[i];
    x.push_back(point.x);
    y.push_back(point.y);
  }
  // Assign a new path
  if (x.size() != pathx.size()) {
    printf("narrow astar : update path x size = %ld, pathx size = %ld\n", x.size(), pathx.size());
    pathx.assign(x.begin(), x.end());
    pathy.assign(y.begin(), y.end());
  } else {
    printf("check_path_in_narrow_area no path updated\n");
    return false;
  }
  return true;
}

// Function judgment for narrow areas
bool check_point_in_narrow_area(const narrow_area& area, point_2d& point)
{
  std::vector<cv::Point2f> contour;
  contour.emplace_back(area.point1_x, area.point1_y);
  contour.emplace_back(area.point2_x, area.point2_y);
  contour.emplace_back(area.point3_x, area.point3_y);
  contour.emplace_back(area.point4_x, area.point4_y);

  if (cv::pointPolygonTest(contour, { point.x, point.y }, false) >= 0) {
    return true;
  }
  return false;
}

}  // namespace navigation_manager
}  // namespace qrb
