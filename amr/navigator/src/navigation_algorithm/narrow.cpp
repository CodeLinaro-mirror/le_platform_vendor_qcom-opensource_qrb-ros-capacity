/*
 * ​​​​​Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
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

namespace navigator
{


#define NARROW_COST (100)  //将narrow 区域的cost 值全部标记为这个cost值。
#define MAX_NARROW (100) //定义狭窄区域的最大长度为500个点，

//函数1，把地图中的狭窄区域标记成特定的cost值。
//函数： path 路径遍历，把路过狭窄区域的path 设置成直线。
//函数2， 遍历path 是否在狭窄区域。

//将map 中narrow 部分的cost 值更新为 特定的cost。
bool  init_gridmap_narrow_area(uint8_t **grid_map,int map_height_size,int map_width_size,
const std::vector<narrow_info> narrow_list,float resolution)
{
  float R[2][2] = {0.0, 0.0, 0.0, 0.0};
  double t[2];
  cv::Point p;

  if (grid_map == NULL)
    return false;

  if (narrow_list.size()==0)
    return true;

  for (int i =0;i<narrow_list.size();i++) {
    //获取当前狭窄区域
    narrow_info  narrow = narrow_list[i];

    // p1 点作为原点， 所以平移量就是对应的坐标
    t[0] = narrow.area.point1_x;  //x表示宽
    t[1] = narrow.area.point1_y;  //y表示高
    //计算旋转量，计算第二个点和第一个点之间的斜率即为旋转角。
    double  delta_x = narrow.area.point2_x - narrow.area.point1_x;
    double  delta_y = narrow.area.point2_y - narrow.area.point1_y;
    if (delta_x == 0.0 ||delta_y == 0.0) {//坐标不存在偏移。
      continue;
    } else {
      double theta = std::atan(delta_y/delta_x);
      R[0][0] = std::cos(theta);
      R[1][1] = R[0][0];
      R[1][0] = std::sin(theta);
      R[0][1] = -R[1][0];
    }
    printf("narraw debug R00=%f R01=%f,R10 =%f ,R11=%f\n",R[0][0] ,R[0][1] ,R[1][0] ,R[1][1] );

    //计算出矩形区域的长和宽
    double weight = hypot(delta_x,delta_y);  //p1 和p2

    double height = hypot(narrow.area.point4_x - narrow.area.point1_x,
                  narrow.area.point4_x - narrow.area.point1_x);   //p1和p4
    //将对应的点标记为特定的cost 值, 通过 resolution 进行栅格化，并四舍五入取整。
    for (double i = 0; i< height; i=i + resolution) {
      for (double j = 0; j< weight; j = j + resolution) {
        double x_n = j;
        double y_n = i;
        double x_p1 = R[0][0] * x_n + R[0][1]*y_n + t[0];
        double y_p1 = R[1][0] * x_n + R[1][1]*y_n + t[1];
        int grid_x = std::round(x_p1);  //宽
        int grid_y = std::round(y_p1);  //高

        // write data
        //printf("narraw debug x_n =%f,y_n =%f \n",x_n,y_n);
        if (grid_y < map_height_size && grid_x <map_width_size &&grid_y >0 &&grid_x>0) {

          //通过渐变式等分cost 值.
          double half_weight = weight * 0.5;
          char narrow_cost = 0;
          float slope = NARROW_COST/half_weight;
          if (x_n < half_weight) {
            narrow_cost = round(NARROW_COST - slope * x_n);
          } else {
            narrow_cost = round(slope * (x_n-half_weight));
          }
          if (grid_map[grid_y][grid_x] > narrow_cost) {
            grid_map[grid_y][grid_x] = narrow_cost;
            printf("===narraw debug grid_y =%d,grid_x =%d, cost=%d \n",grid_y,grid_x,narrow_cost);
          }
        }
      }
    }
  }

  return true;
}

//函数判断path 是否经过 狭窄区域。
bool check_path_in_narrow_area(std::vector<float> &pathx,
      std::vector<float> &pathy, const std::vector<narrow_info> narrow_list)
{
  narrow_area narr_area;
  point_2d  point;
  auto path_len = pathx.size();
  std::vector<float> x;
  std::vector<float> y;
  int out_narr_index = 0;

  if (pathx.size() == 0 || pathy.size() != pathx.size() || narrow_list.size() == 0)
    return false;

  point.x = pathx[0];
  point.y = pathy[0];
  for(int i = 0; i <path_len; i++ ) {
    point.x = pathx[i];
    point.y = pathy[i];
    for(auto narr = narrow_list.begin(); narr != narrow_list.end(); narr++) {
      narr_area = narr->area;
      //判断当前点是否在narrow 区域里面
      if(check_point_in_narrow_area(narr_area,point)) {
        //当前path 在狭窄区域里面。
        int check = MAX_NARROW;
        point_2d p1 = point;
        int present_path_index = i+1;
        point_2d p2;
        printf("check_path_in_narrow_area  present_path_index =%d \n",present_path_index);

        while (check > 0 && present_path_index < path_len) {
          //找出从当前狭窄区域出去的点。
          p2.x = pathx[present_path_index];
          p2.y = pathy[present_path_index];
          if (check_point_in_narrow_area(narr_area,p2)) {
            present_path_index ++;
            check --;
            continue;
          } else
          //path 存在振荡，不能只判断一个点，需要向前多判断几个点
          out_narr_index = 0;
          point_2d p2_continue;
          bool is_oscillate = false;
          while (out_narr_index < 40) {
            out_narr_index = out_narr_index +1;
            p2_continue.x = pathx[out_narr_index + present_path_index];
            p2_continue.y = pathy[out_narr_index + present_path_index];
            if (check_point_in_narrow_area(narr_area,p2_continue) ) { //在狭窄区域里面
              is_oscillate = true;
              break;
            }
            out_narr_index = out_narr_index +1;
            if (out_narr_index + present_path_index >= path_len)
              break;
          }
          if (true == is_oscillate) {//有振荡，继续寻找出点
            continue;
          } else { //没有振荡,找到出点
            break;
          }
        }
        //判断是否超出范围，
        if (check == 0 || present_path_index >= path_len) {
          printf("check_path_in_narrow_area  narrow path error\n");
          //不作额外处理。进区域里面出不来了。
        } else { //没有超过范围，则把当前的路径和两个顶点相连接。
          //判断两个点的连接方式, 并把连接点push 进xy 向量里面。
          //判断当前两个顶点的有效性
          point_2d marked_point1 = *narr->marked_point1;
          point_2d marked_point2 = *narr->marked_point2;
          if (check_point_in_narrow_area(narr_area,marked_point1) &&
              check_point_in_narrow_area(narr_area,marked_point2) ) {
            printf("narrow astar : add marked_point1 in path\n");
            //计算出入点到两点的距离。
            float dist_1 = hypot(marked_point1.x -p2.x ,marked_point1.y - p2.y);
            float dist_2 = hypot(marked_point2.x -p2.x ,marked_point2.y - p2.y);
            //添加p1给path
            x.push_back(p1.x);
            y.push_back(p1.y);
            if (dist_1 > dist_2) {  //point2 靠近p2点, point1 靠近p1点
              x.push_back(marked_point1.x);
              y.push_back(marked_point1.y);
              x.push_back(marked_point2.x);
              y.push_back(marked_point2.y);
            } else {  //point2 靠近p1点, point1 靠近p2点
              x.push_back(marked_point2.x);
              y.push_back(marked_point2.y);
              x.push_back(marked_point1.x);
              y.push_back(marked_point1.y);
            }
              //x.push_back(p2.x);
              //y.push_back(p2.y);
          } else {
            printf("error: check_path_in_narrow_area  marked_point1 out of narrow area\n");
          }
          printf("check_path_in_narrow_area  present_path_index =%d \n",present_path_index);
          //记得更新astar 里面的path 长度。
        }
        i = present_path_index;
        break; //狭窄区域不存在重合的情况下,跳出狭窄检索,继续剩余的path 处理
      }
    }
    point.x = pathx[i];
    point.y = pathy[i];
    x.push_back(point.x);
    y.push_back(point.y);
  }
  //赋值新的path
  if (x.size() !=pathx.size()) {
    printf("narrow astar : update path x size = %ld, pathx size = %ld\n",x.size(),pathx.size());
    pathx.assign(x.begin(),x.end());
    pathy.assign(y.begin(),y.end());
  } else {
    printf("check_path_in_narrow_area no path updated\n");
    return false;
  }
  return true;
}

//函数判断狭窄区域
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

}