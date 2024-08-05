/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "narrow_drawer.hpp"
#include <sys/stat.h>
#include <sys/types.h>

using namespace cv;
using namespace std;

namespace qrb
{
namespace navigation_manager
{

NarrowDrawer::NarrowDrawer()
{
  magnification_ = 100;  // magnification_ > 0
  last_time_stampe_ = 0;
}

NarrowDrawer::~NarrowDrawer() {}

void NarrowDrawer::draw_narrow(std::vector<gline>& m_gline, POINT& start, POINT& end,
                               POINT& base_point, POINT& anchor_point)
{
  RCLCPP_DEBUG(logger_, "Draw narrow");
  src_ = Mat(HEIGHT, WIDTH, CV_8UC3, Scalar(255, 255, 255));
  src_.setTo(255);

  draw_coordinate();
  draw_robot();
  draw_narrow_wall(m_gline);
  draw_narrow_path(start, end);
  draw_amr_to_base_point(base_point);
  draw_amr_to_anchor_point(anchor_point);

  string file_name = "";
  if (!get_file_name(file_name)) {
    return;
  };

  // Need to remove this line, otherwise build failed with recipe
  imwrite(file_name, src_);
}

/*              top
 *            __________x/width
 *           |    |     |
 *      left |----|-----| right
 *  y/height |____|_____|
 *              bottom
 */
void NarrowDrawer::draw_coordinate()
{
  Scalar grey = Scalar(192, 192, 192);

  double top_x = WIDTH / 2;
  double top_y = 0;
  double bottom_x = WIDTH / 2;
  double bottom_y = HEIGHT;
  double left_x = 0;
  double left_y = HEIGHT / 2;
  double right_x = WIDTH;
  double right_y = HEIGHT / 2;

  origin_x_ = WIDTH / 2;
  origin_y_ = HEIGHT / 2;

  Point top(top_x, top_y);
  Point bottom(bottom_x, bottom_y);
  draw_line(top, bottom, grey);

  Point left(left_x, left_y);
  Point right(right_x, right_y);
  draw_line(left, right, grey);
}

void NarrowDrawer::draw_robot()
{
  Scalar cyan = Scalar(255, 255, 0);
  double x = 0.5;
  double y = 0;
  convert_to_image_point(x, y);
  Point p2(x, y);
  Point p1(origin_x_, origin_y_);
  draw_line(p1, p2, cyan);
}

void NarrowDrawer::draw_narrow_wall(std::vector<navigation_manager::gline>& m_gline)
{
  Scalar red = Scalar(0, 0, 255);

  for (std::vector<navigation_manager::gline>::const_iterator cit = m_gline.begin();
       cit != m_gline.end(); ++cit) {
    double x1 = cit->x1;
    double y1 = cit->y1;
    convert_to_image_point(x1, y1);
    Point p1(x1, y1);
    double x2 = cit->x2;
    double y2 = cit->y2;
    convert_to_image_point(x2, y2);
    Point p2(x2, y2);

    draw_line(p1, p2, red);
  }
}

void NarrowDrawer::draw_narrow_path(POINT& start, POINT& end)
{
  Scalar green = Scalar(0, 255, 0);  // BGR
  Scalar black = Scalar(0, 0, 0);

  double middle_x = (start.x + end.x) / 2;
  double middle_y = (start.y + end.y) / 2;
  convert_to_image_point(middle_x, middle_y);
  Point mp(middle_x, middle_y);

  double x1 = start.x;
  double y1 = start.y;
  convert_to_image_point(x1, y1);
  Point p1(x1, y1);
  draw_line(p1, mp, green);

  double x2 = end.x;
  double y2 = end.y;
  convert_to_image_point(x2, y2);
  Point p2(x2, y2);
  draw_line(mp, p2, black);
}

void NarrowDrawer::draw_amr_to_base_point(POINT& base_point)
{
  Scalar yellow = Scalar(0, 255, 255);
  double x = base_point.x;
  double y = base_point.y;
  convert_to_image_point(x, y);
  Point p1(x, y);
  Point p2(origin_x_, origin_y_);
  draw_line(p1, p2, yellow);
}

void NarrowDrawer::draw_amr_to_anchor_point(POINT& anchor_point)
{
  Scalar blue = Scalar(255, 0, 0);
  double x = anchor_point.x;
  double y = anchor_point.y;
  convert_to_image_point(x, y);
  Point p1(x, y);
  Point p2(origin_x_, origin_y_);
  draw_line(p1, p2, blue);
}

void NarrowDrawer::draw_line(Point start, Point end, Scalar color)
{
  cv::line(src_, start, end, color, 1, 8);
}

bool NarrowDrawer::get_file_name(string& file_name)
{
  string file_header = "navigator/narrow/";
  double current_time_stampe = rclcpp::Clock().now().seconds();
  string name;
  RCLCPP_DEBUG(logger_, "last_time_stampe_(%s)", to_string((int)last_time_stampe_).c_str());

  if (last_time_stampe_ == 0) {
    last_time_stampe_ = current_time_stampe;
    nav_duration_ = 1;
    name = to_string(nav_duration_);
    current_folder_ = to_string((int)current_time_stampe);
    string path = file_header + current_folder_;
    const char* directory_name = path.c_str();
    int ret = mkdir(directory_name, 0755);
    if (ret) {
      RCLCPP_ERROR(logger_, "create dir failed(%d)", ret);
    }

    file_name = file_header + current_folder_ + "/" + name + ".png";
    RCLCPP_INFO(logger_, "file_name(%s)", file_name.c_str());
    return true;
  }

  int duration = (int)(current_time_stampe - last_time_stampe_);
  // Draw simulation trajectory every one second
  if (duration < 1) {
    return false;
  }

  if (current_time_stampe != 0) {
    last_time_stampe_ = current_time_stampe;
  } else {
    RCLCPP_INFO(logger_, "current_time_stampe is 0");
    return false;
  }
  nav_duration_ += duration;

  name = to_string(nav_duration_);
  file_name = file_header + current_folder_ + "/" + name + ".png";
  RCLCPP_INFO(logger_, "file_name(%s)", file_name.c_str());
  return true;
}
/*                      width
 *          ----------------------->x
 *         |          ^ y
 *         |          |
 * heigth  |          |----  P(x, y) ---> (origin_x + x, origin_y - y)
 *         |__________|____|______>x
 *         |          | origin(0, 0) ---> (origin_x, origin_y)
 *         |          |
 *         |          |
 *       y V
 */
void NarrowDrawer::convert_to_image_point(double& x, double& y)
{
  double tmp_x = x;
  double tmp_y = y;
  x = origin_x_ + tmp_x * magnification_;
  y = origin_y_ - tmp_y * magnification_;
}

void NarrowDrawer::magnification(double& x, double& y)
{
  x = x * magnification_;
  y = y * magnification_;
}
}  // namespace navigation_manager
}  // namespace qrb
