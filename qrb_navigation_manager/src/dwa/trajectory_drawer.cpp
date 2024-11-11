/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_drawer.hpp"
#include "binary_cost_map.hpp"
#include <sys/stat.h>
#include <sys/types.h>

using namespace cv;

namespace qrb {
namespace navigation_manager {

TrajectoryDrawer::TrajectoryDrawer() {
  magnification_ = 150; // magnification_ > 0
  last_time_stampe_ = 0;
}

TrajectoryDrawer::~TrajectoryDrawer() {}

void TrajectoryDrawer::show_trajectories() {
  RCLCPP_DEBUG(logger_, "=======show simulation trajectories");
  cv::Mat src;

  // Need to remove these two lines, otherwise build failed with recipe
  src = imread("trajectory/1.png");
  cv::imshow("simulation trajectories", src);
}

void TrajectoryDrawer::draw_trajectories(vector<point_2d> global_path,
                                         Trajectory best_traj,
                                         vector<Trajectory> sim_trajs) {
  RCLCPP_DEBUG(logger_, "Draw trajectories");
  src_ = Mat(480, 640, CV_8UC3, Scalar(255, 255, 255));
  src_.setTo(255);

  draw_global_path(global_path);
  draw_simulation_trajectories(sim_trajs);

  RCLCPP_DEBUG(logger_, "Draw best trajectory, vel(%lf, %lf, %lf)",
               best_traj.get_x_velocity(), best_traj.get_y_velocity(),
               best_traj.get_angular_velocity());
  Scalar red = Scalar(0, 0, 255);
  draw_trajectory(best_traj, red);
  draw_amr_angle(best_traj);

  string file_name = "";
  if (!get_file_name(file_name)) {
    return;
  };

  // Need to remove this line, otherwise build failed with recipe
  imwrite(file_name, src_);
}

void TrajectoryDrawer::draw_simulation_trajectories(vector<Trajectory> trajs) {
  RCLCPP_INFO(logger_, "Draw simulation trajectories");
  Scalar grey = Scalar(192, 192, 192); // BGR
  Scalar yellow = Scalar(0, 255, 255);
  Scalar black = Scalar(0, 0, 0);
  Scalar cyan = Scalar(255, 255, 0);
  Scalar blue = Scalar(255, 0, 0);

  vector<Scalar> colors;
  colors.push_back(grey);
  colors.push_back(yellow);
  colors.push_back(black);
  colors.push_back(cyan);
  colors.push_back(blue);

  uint32_t size = trajs.size();
  RCLCPP_DEBUG(logger_, "Draw simulation trajectories(size = %d)", size);
  for (int i = 0; i < size; i++) {
    Trajectory traj = trajs[i];
    uint32_t index = i % 5;
    RCLCPP_DEBUG(logger_, "Draw color(index = %d), vel(%lf,%lf)", index,
                 traj.get_x_velocity(), traj.get_angular_velocity());
    draw_trajectory(traj, colors[index]);
  }
}

void TrajectoryDrawer::draw_global_path(vector<point_2d> path) {
  Scalar green = Scalar(0, 255, 0); // BGR
  uint32_t size = path.size();
  RCLCPP_DEBUG(logger_, "Draw global path(size = %d)", size);
  for (int i = 0; i < (size - 1); i++) {
    double start_x = path[i].x * magnification_;
    double start_y = path[i].y * magnification_;
    double end_x = path[i + 1].x * magnification_;
    double end_y = path[i + 1].y * magnification_;
    RCLCPP_DEBUG(logger_, "Draw_global_path on cost map(%lf,%lf)", start_x,
                 start_y);
    convert_to_image_point(start_x, start_y);
    convert_to_image_point(end_x, end_y);
    RCLCPP_DEBUG(logger_, "Draw_global_path(%lf,%lf)", start_x, start_y);
    Point start(start_x, start_y);
    Point end(end_x, end_y);

    draw_line(start, end, green);
  }
}

void TrajectoryDrawer::draw_trajectory(Trajectory traj, Scalar color) {
  uint32_t size = traj.get_points_size();
  if (size <= 1) {
    return;
  }
  RCLCPP_DEBUG(logger_, "Point size = %d of trajectory", size);
  for (int i = 0; i < (size - 1); i++) {
    double start_x, start_y, start_theta;
    double end_x, end_y, end_theta;
    traj.get_point(i, start_x, start_y, start_theta);
    traj.get_point(i + 1, end_x, end_y, end_theta);
    magnification(start_x, start_y);
    magnification(end_x, end_y);
    convert_to_image_point(start_x, start_y);
    convert_to_image_point(end_x, end_y);

    Point start(start_x, start_y);
    Point end(end_x, end_y);

    draw_line(start, end, color);
  }
}

void TrajectoryDrawer::draw_line(Point start, Point end, Scalar color) {
  // Need to remove this line, otherwise build failed with recipe
  line(src_, start, end, color, 1, 8);
}

void TrajectoryDrawer::draw_arc(Point center, int radius, Point start,
                                Point end, Scalar color) {
  vector<Point> points;
  double angle_start = atan2((start.y - center.y), (start.x - center.x));
  double angle_end = atan2((end.y - center.y), (end.x - center.x));
  double angle_arc = angle_start - angle_end;

  double angle = angle_arc * 180.0 / CV_PI;

  if (angle == 0) {
    RCLCPP_DEBUG(logger_, "Draw circle");
    // Need to remove this line, otherwise build failed with recipe
    circle(src_, center, radius, color, 1, 8, 0);
    return;
  }

  if (angle < 0) {
    angle = 360 + angle;
  }

  int count = floor(angle / 10);
  points.push_back(start);
  for (int i = 0; i < count; i++) {
    double sin_rot = sin(-(10 * (i + 1) * CV_PI) / 180);
    double cos_rot = cos(-(10 * (i + 1) * CV_PI) / 180);

    int x = center.x + cos_rot * (start.x - center.x) -
            sin_rot * (start.y - center.y);
    int y = center.y + sin_rot * (start.x - center.x) -
            cos_rot * (start.y - center.y);

    points.push_back(Point(x, y));
  }
  points.push_back(end);

  for (int i = 0; i < points.size(); i++) {
    // Need to remove this line, otherwise build failed with recipe
    line(src_, points[i], points[i + 1], color, 1, 8);
  }
  points.clear();
}

bool TrajectoryDrawer::get_file_name(string &file_name) {
  string file_header = "trajectory/";
  double current_time_stampe = rclcpp::Clock().now().seconds();
  string name;
  RCLCPP_DEBUG(logger_, "last_time_stampe_(%s)",
               to_string((int)last_time_stampe_).c_str());

  if (last_time_stampe_ == 0) {
    last_time_stampe_ = current_time_stampe;
    nav_duration_ = 1;
    name = to_string(nav_duration_);
    current_folder_ = to_string((int)current_time_stampe);
    string path = file_header + current_folder_;
    const char *directory_name = path.c_str();
    int ret = mkdir(directory_name, 0755);
    if (ret) {
      RCLCPP_INFO(logger_, "create dir failed(%d)", ret);
    }

    file_name = file_header + current_folder_ + "/" + name + ".png";
    RCLCPP_DEBUG(logger_, "file_name(%s)", file_name.c_str());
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
  RCLCPP_DEBUG(logger_, "file_name(%s)", file_name.c_str());
  return true;
}
/*             width
 *          __________x
 *         |   p      |
 * heigth  |    |-----|
 *       y |____|_____|
 */
void TrajectoryDrawer::convert_to_image_point(double &x, double &y) {
  double image_width = 4 * magnification_; // resolution * local_cost_map width
  double image_heigth =
      4 * magnification_; // resolution * local_cost_map heigth
  double tmp_x = x;
  double tmp_y = y;
  x = image_width - tmp_y;
  y = image_heigth - tmp_x;
}

void TrajectoryDrawer::magnification(double &x, double &y) {
  x = x * magnification_;
  y = y * magnification_;
}

void TrajectoryDrawer::draw_amr_angle(Trajectory traj) {
  double start_x, start_y, start_theta;
  traj.get_point(0, start_x, start_y, start_theta);

  double angle_dist = 0.5;
  double end_x, end_y;
  end_x = start_x + angle_dist * cos(start_theta);
  end_y = start_y + angle_dist * sin(start_theta);

  RCLCPP_DEBUG(logger_, "src(%lf, %lf)(%lf)", cos(start_theta),
               sin(start_theta), M_PI);

  RCLCPP_DEBUG(logger_, "pianyi(%lf, %lf)", angle_dist * cos(start_theta),
               angle_dist * sin(start_theta));

  RCLCPP_DEBUG(logger_, "Draw current position(%lf, %lf, %lf) to  (%lf, %lf)",
               start_x, start_y, start_theta, end_x, end_y);

  magnification(start_x, start_y);
  magnification(end_x, end_y);
  convert_to_image_point(start_x, start_y);
  convert_to_image_point(end_x, end_y);

  Point start(start_x, start_y);
  Point end(end_x, end_y);

  RCLCPP_DEBUG(logger_, "Draw current position(%lf, %lf) to  (%lf, %lf)",
               start_x, start_y, end_x, end_y);

  Scalar purple = Scalar(255, 128, 255); // BGR
  draw_line(start, end, purple);
}

} // namespace navigation_manager
} // namespace qrb
