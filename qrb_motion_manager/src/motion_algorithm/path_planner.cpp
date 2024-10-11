// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_algorithm/path_planner.hpp"

namespace qrb
{
namespace motion_manager
{

PathPlanner::PathPlanner(bool debug)
{
  std::cout << "PathPlanner  create" << std::endl;
  debug_ = debug;
}

PathPlanner::~PathPlanner()
{
  std::cout << "PathPlanner  destroy" << std::endl;
}

void PathPlanner::convert_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                         motion_pose& start_pose,
                                         double unit,
                                         std::vector<motion_pose>& path)
{
  std::cout << "PathPlanner  convert_motion_to_path" << std::endl;
  switch (motion->motion_type)
  {
    case MOTION_TYPE::ARC_MOTION:
      convert_arc_motion_to_path(motion, start_pose, unit, path);
      break;
    case MOTION_TYPE::CIRCLE_MOTION:
      convert_circle_motion_to_path(motion, start_pose, unit, path);
      break;
    case MOTION_TYPE::LINE_MOTION:
      convert_line_motion_to_path(motion, start_pose, unit, path);
      break;
    default:
      std::cerr << "PathPlanner  error motion type convert to path" << std::endl;
      break;
  }
}

void PathPlanner::convert_circle_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                                motion_pose& start_pose,
                                                double unit,
                                                std::vector<motion_pose>& path)
{

  std::string type = StringUtil::motion_type_to_string(motion->motion_type).c_str();
  std::cout << "PathPlanner  convert_circle_motion_to_path, type:" << type << std::endl;

  std::shared_ptr<CircleMotionInfo> circle_motion
    = std::dynamic_pointer_cast<CircleMotionInfo>(motion);
  if (circle_motion == nullptr) {
    std::cerr << "PathPlanner  CircleMotionInfo convert error" << std::endl;
    return;
  }

  double center_point_x;
  double center_point_y;
  double current_angle;
  double target_angle;

  if (circle_motion->direction) {
    center_point_x = start_pose.x - circle_motion->radius * sin(start_pose.angle);
    center_point_y = start_pose.y + circle_motion->radius * cos(start_pose.angle);
    current_angle = start_pose.angle - PI / 2.0f;
    target_angle = current_angle + PI * 2 * circle_motion->lap_num;
  } else {
    center_point_x = start_pose.x + circle_motion->radius * sin(start_pose.angle);
    center_point_y = start_pose.y - circle_motion->radius * cos(start_pose.angle);
    current_angle = start_pose.angle + PI / 2.0f;
    target_angle = current_angle - PI * 2 * circle_motion->lap_num;
  }

  if (debug_) {
    std::cout << "radius:" << circle_motion->radius << ", unit:" << unit
              << ", start_x:" << start_pose.x << ", start_y:" << start_pose.y
              << ", start_angle:" << start_pose.angle << std::endl;
    std::cout << "center_point_x:" << center_point_x << ", center_point_y:" << center_point_y
              << ", current_angle:" << current_angle << ", target_angle:" << target_angle
              << std::endl;
  }

  int index = 0;
  bool planning_end = false;
  while (!planning_end)
  {
    motion_pose pose;
    pose.x = center_point_x + circle_motion->radius * cos(current_angle);
    pose.y = center_point_y + circle_motion->radius * sin(current_angle);
    pose.angle = start_pose.angle + unit * index;
    if (debug_) {
      std::cout << "convert_circle_motion_to_path index:" << index << ", x:" << pose.x
                << ", y:" << pose.y << ", angle:" << pose.angle << std::endl;
    }

    path.push_back(pose);
    if (circle_motion->direction) {
      current_angle += unit;
    } else {
      current_angle -= unit;
    }
    index++;

    if (std::fabs(target_angle - current_angle) < unit) {
      planning_end = true;
    }
  }
  std::cout << "PathPlanner  convert_circle_motion_to_path end, size:" << index << std::endl;
}

void PathPlanner::convert_arc_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                             motion_pose& start_pose,
                                             double unit,
                                             std::vector<motion_pose>& path)
{
  std::string type = StringUtil::motion_type_to_string(motion->motion_type).c_str();
  std::cout << "PathPlanner  convert_arc_motion_to_path, type:" << type << std::endl;

  std::shared_ptr<ArcMotionInfo> arc_motion
      = std::dynamic_pointer_cast<ArcMotionInfo>(motion);
  if (arc_motion == nullptr) {
    std::cerr << "ArcMotionInfo convert error" << std::endl;
    return;
  }

  double center_point_x;
  double center_point_y;
  double current_angle;
  if (arc_motion->angle >= 0) {
    center_point_x = start_pose.x - arc_motion->radius * sin(start_pose.angle);
    center_point_y = start_pose.y + arc_motion->radius * cos(start_pose.angle);
    current_angle = start_pose.angle - PI / 2.0f;
  } else {
    center_point_x = start_pose.x + arc_motion->radius * sin(start_pose.angle);
    center_point_y = start_pose.y - arc_motion->radius * cos(start_pose.angle);
    current_angle = start_pose.angle + PI / 2.0f;
  }
  double target_angle = current_angle + arc_motion->angle;

  if (debug_) {
    std::cout << "radius:" << arc_motion->radius << ", unit:" << unit
              << ", start_x:" << start_pose.x << ", start_y:" << start_pose.y
              << ", start_angle:" << start_pose.angle << std::endl;
    std::cout << "center_point_x:" << center_point_x << ", center_point_y:" << center_point_y
              << ", current_angle:" << current_angle << ", target_angle:" << target_angle
              << std::endl;
  }

  int index = 0;
  bool planning_end = false;
  while (!planning_end)
  {
    motion_pose pose;
    pose.x = center_point_x + arc_motion->radius * cos(current_angle);
    pose.y = center_point_y + arc_motion->radius * sin(current_angle);
    pose.angle = start_pose.angle + unit * index;
    if (debug_) {
      std::cout << "convert_arc_motion_to_path index:" << index << ", x:" << pose.x
                << ", y:" << pose.y << ", angle:" << pose.angle << std::endl;
    }
    path.push_back(pose);

    if (arc_motion->angle >= 0) {
      current_angle += unit;
    } else {
      current_angle -= unit;
    }
    index++;

    if (std::fabs(target_angle - current_angle) < unit) {
      planning_end = true;
    }
  }
  std::cout << "PathPlanner  convert_arc_motion_to_path end, size:" << index << std::endl;
}

void PathPlanner::convert_line_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                              motion_pose& start_pose,
                                              double unit,
                                              std::vector<motion_pose>& path)
{
  std::string type = StringUtil::motion_type_to_string(motion->motion_type).c_str();
  std::cout << "PathPlanner  convert_line_motion_to_path, type:" << type << std::endl;

  std::shared_ptr<LineMotionInfo> line_motion
      = std::dynamic_pointer_cast<LineMotionInfo>(motion);
  if (line_motion == nullptr) {
    std::cerr << "LineMotionInfo convert error" << std::endl;
    return;
  }

  double current_distance = 0;
  int index = 0;
  if (debug_) {
    std::cout << "distance:" << line_motion->distance << ", unit:" << unit << ", start_x:"
              << start_pose.x << ", start_y:" << start_pose.y << ", start_angle: "
              << start_pose.angle << std::endl;
  }

  while (current_distance <= line_motion->distance)
  {
    motion_pose pose;
    pose.x = start_pose.x + current_distance * cos(start_pose.angle);
    pose.y = start_pose.y + current_distance * sin(start_pose.angle);
    pose.angle = start_pose.angle;
    if (debug_) {
      std::cout << "index:" << index << ", pose.x:" << pose.x << ", pose.y:" << pose.y
                << ", pose.angle:" << pose.angle << std::endl;
    }
    path.push_back(pose);
    index++;
    current_distance += unit;
  }

  std::cout << "PathPlanner  convert_line_motion_to_path end, size:" << index << std::endl;
}

}  // namespace motion_manager
}  // namespace qrb
