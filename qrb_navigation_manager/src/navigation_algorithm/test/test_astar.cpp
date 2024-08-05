/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include <vector>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <opencv2/opencv.hpp>
#include <opencv2/plot.hpp>

#include "rclcpp/rclcpp.hpp"
#include "navigation_algorithm/astar.hpp"
#include "marking_system/narrow_info.hpp"

using namespace cv;

uint8_t grid_map[50][40] = { 0 };
/*	{{150,3,4,5},
            {1,255,254,5},
            {1,201,202,5},
            {1,1,1,5},
            {1,1,1,5}}; */

uint16_t start[2] = { 125, 25 };  // height=25,width=125
// uint16_t goal[2] ={100,165};
uint16_t goal[2] = { 85, 100 };
// uint16_t goal[2] ={130,135};

std::vector<float> path_x;
std::vector<float> path_y;

void array2Mat(cv::Mat* image, uint8_t** img_data, int height, int width);
// Draw a grid diagram
void plot_grid(cv::Mat* image, int image_h, int image_w, int pixel, uint8_t cost);

int main(int argc, char* argv[])
{
  int i, j;
  uint8_t** map;
  int** cost_map;
  uint32_t cost_map_height;
  uint32_t cost_map_width;
  double resolution;
  uint32_t map_size;
  std::ifstream f_cost;
  uint16_t map_x = 0;
  uint16_t map_y = 0;

  // narrow area
  struct navigation_manager::narrow_info narrow_area;
  narrow_area.marked_point1 = std::make_shared<navigation_manager::point_2d>();
  narrow_area.marked_point2 = std::make_shared<navigation_manager::point_2d>();

  narrow_area.id = 0;
  narrow_area.marked_point1->x = 120;  // width
  narrow_area.marked_point1->y = 50;   // heigh
  narrow_area.marked_point2->x = 110;  // width
  narrow_area.marked_point2->y = 60;   // heigh
  narrow_area.area.point1_x = 120;
  narrow_area.area.point1_y = 40;
  narrow_area.area.point2_x = 130;
  narrow_area.area.point2_y = 50;
  narrow_area.area.point3_x = 110;
  narrow_area.area.point3_y = 70;
  narrow_area.area.point4_x = 100;
  narrow_area.area.point4_y = 60;

  // Read costmap from txt

  f_cost.open("src/navigation_algorithm/test/costmap.txt", std::ios::in);
  if (f_cost.fail()) {
    std::cout << "No costmap file." << std::endl;
  } else {
    int cost_value = 1;
    f_cost >> cost_map_height;
    f_cost >> cost_map_width;
    f_cost >> resolution;
    f_cost >> map_size;
    std::cout << "h =" << cost_map_height << "\tw=" << cost_map_width << std::endl;
    std::cout << "resolution =" << resolution << "\tmap_size=" << map_size << std::endl;

    std::string tmp;

    cost_map = new int*[cost_map_height];
    getline(f_cost, tmp, '\n');

    for (i = 0; i < cost_map_height; i++) {
      cost_map[i] = new int[cost_map_width];
      getline(f_cost, tmp, '\n');
      replace(tmp.begin(), tmp.end(), ',', ' ');
      std::istringstream i_stream(tmp);
      std::string s;
      for (j = 0; j < cost_map_width; j++) {
        i_stream >> s;
        if (s == "-1")
          cost_value = 255;
        else
          cost_value = atoi(s.c_str());
        // std::cout<<"tmp single string="<<s<<"cost_value="<<cost_value<<std::endl;
        cost_map[i][j] = cost_value;
      }
    }
    std::cout << "read costmap done , the size =" << map_size << "\t height=" << cost_map_height
              << "\twidth=" << cost_map_width << std::endl;
  }

  f_cost.close();

  // get path
  map_x = cost_map_height;
  map_y = cost_map_width;

  map = new uint8_t*[map_x];
  for (int i = 0; i < map_x; i++) {
    map[i] = new uint8_t[map_y];
  }

  for (i = 0; i < map_x; i++) {
    for (j = 0; j < map_y; j++) {
      map[i][j] = cost_map[i][j];
      // printf("%d\t", map[i][j]);
    }
    // printf("\n");
  }

  std::cout << "init start \n " << std::endl;
  std::unique_ptr<navigation_manager::Astar> astar_planner_;
  astar_planner_ = std::make_unique<navigation_manager::Astar>();

  std::cout << "init map start address 2222 = " << map << std::endl;
  astar_planner_->set_gridmap(map, map_x, map_y);
  std::cout << "init map ok \n " << std::endl;
  astar_planner_->set_map_start_goal_vertex(start, goal);
  std::cout << "init ok \n " << std::endl;

  // Set up narrow areas
  std::vector<navigation_manager::narrow_info> narrow_list;
  narrow_list.push_back(narrow_area);
  astar_planner_->set_narrow_info(narrow_list);

  // use astar get path
  if (astar_planner_->get_astar_path(path_x, path_y)) {
    std::cout << "test astar get path \n\n " << std::endl;
    std::cout << "path_x:path_y \n " << std::endl;
    for (i = 0; i < path_x.size(); i++) {
      std::cout << "x:" << path_x[i] << "\t y: " << path_y[i] << "\n" << std::endl;
    }

  } else {
    std::cout << "test astar failed \n\n " << std::endl;
  }

  std::cout << "test astar end \n\n " << std::endl;

  for (i = 0; i < map_x; i++) {
    delete[] map[i];
    delete[] cost_map[i];
  }
  delete[] map;
  delete[] cost_map;
}

// Convert a two-dimensional array of unsigned char type to a Mat data class of OpenCV
void array2Mat(cv::Mat* image, uint8_t** img_data, int height, int width)
{
  for (unsigned int i = 0; i < height; i++) {
    for (unsigned int j = 0; j < width; j++) {
      image->at<uchar>(i, j) = img_data[i][j];
    }
  }
}

// Draw a grid diagram
void plot_grid(cv::Mat* image, int image_h, int image_w, int pixel, uint8_t cost)
{
  int start_h = image_h;
  int start_w = image_w;
  Rect rec;

  rec = cv::Rect(cv::Point(image_h + 1, image_w + 1),
                 cv::Point(image_h + pixel - 1, image_w + pixel - 1));
  std::vector<Point> contour;
  contour.push_back(rec.tl());
  contour.push_back(Point(rec.tl().x + rec.width, rec.tl().y));
  contour.push_back(Point(rec.tl().x + rec.width, rec.tl().y + rec.height));
  contour.push_back(Point(rec.tl().x, rec.tl().y + rec.height));

  Scalar line_color_black = Scalar(0, 0, 0);
  Point ss(start_h, start_w);
  Point ee(start_h, start_w + pixel);
  line(*image, ss, ee, line_color_black, 1, 8);

  Point e2(start_h + pixel, start_w);
  line(*image, ss, e2, line_color_black, 1, 8);
  // fillPoly, the second parameter of the function is a two-dimensional array!!
  cv::fillConvexPoly(*image, contour, cv::Scalar(0, 0, cost));
  /*
      for (int i=start_h+1;i<start_h+pixel-1;i++){
          for (int j=start_w+1;j<start_w+pixel-1;j++){
              image->at<uchar>(i, j)= cost;
          }
      }
      */
}
