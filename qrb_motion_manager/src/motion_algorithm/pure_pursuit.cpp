// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_algorithm/pure_pursuit.hpp"

namespace qrb
{
namespace motion_manager
{

PurePursuit::PurePursuit(bool debug)
{
  std::cout << "PurePursuit  create" << std::endl;
  debug_ = debug;
}

PurePursuit::~PurePursuit()
{
  std::cout << "PurePursuit  destroy" << std::endl;
}

void PurePursuit::set_path(std::vector<motion_pose> & path, double front_distance)
{
  std::cout << "PurePursuit  set_path" << std::endl;
  path_ = path;
  front_distance_ = front_distance;
  next_index_ = 0;
}

int PurePursuit::calculate_velocity_from_path(motion_pose pose,
    motion_velocity & velocity,
    int index_offset_range)
{
  if (debug_) {
    std::cout << "PurePursuit  calculate_velocity_from_path" << std::endl;
  }

  // checkeck to path end
  if (next_index_ >= path_.size() - 1) {
    std::cout << "PurePursuit  path index to end" << std::endl;
    return path_.size() - 1;
  }

  // get nearest pose index
  int nearest_index = get_nearest_pose_index(next_index_, pose, index_offset_range);
  if (nearest_index == -1) {
    return -1;
  }

  // get front distance target_index
  int target_index = get_front_pose_index(nearest_index, pose, index_offset_range);
  if (target_index == -1) {
    return -1;
  }

  // calcute velocity
  CALCULATE_STATUS result = calculate_vel(pose, target_index, velocity);
  if (result == CALCULATE_STATUS::ON_RUNNING) {
    return nearest_index;
  } else if (result == CALCULATE_STATUS::END_PATH) {
    return path_.size() - 1;
  } else {
    return -1;
  }
}

// Find the index of the pose on the path that is nearest to robot current pose.
int PurePursuit::get_nearest_pose_index(int start_index, motion_pose pose, int index_offset_range)
{
  if (debug_) {
    std::cout << "PurePursuit  get_nearest_point_index" << std::endl;
  }
  int path_size = path_.size();
  if (start_index >= path_size) {
    std::cerr << "start index error" << std::endl;
    return -1;
  }

  double min_distance = 0;
  int min_distance_index = start_index;
  for (int i = start_index; i < path_size; i++) {
    if (i >= start_index + index_offset_range) {
      break;
    }
    double distance = calculate_pose_distance(pose, path_[i]);
    if (i == start_index || distance < min_distance) {
      min_distance = distance;
      min_distance_index = i;
    }
  }
  if (debug_) {
    std::cout << "start_index:" << start_index << ", min_distance_index:" << min_distance_index
              << ", min_distance:" << min_distance << std::endl;
  }
  next_index_ = min_distance_index + 1;
  return min_distance_index;
}

// Starting from the nearest point on the path,
// find the first point that is greater than front_distance from the current pose.
int PurePursuit::get_front_pose_index(int start_index, motion_pose pose, int index_offset_range)
{
  if (debug_) {
    std::cout << "PurePursuit  get_front_point_index" << std::endl;
  }
  int path_size = path_.size();
  if (start_index >= path_size) {
    std::cerr << "start index error" << std::endl;
    return -1;
  }

  for (int i = start_index; i < path_size; i++) {
    if (i >= start_index + index_offset_range) {
      break;
    }

    double distance = calculate_pose_distance(pose, path_[i]);
    if (distance >= front_distance_) {
      if (debug_) {
        std::cout << "start_index:" << start_index << ", front_pose_index:" << i
                  << ", distance:" << distance << std::endl;
      }
      return i;
    }
  }

  // if not point distance >= fornt_distance_, return lastest pose index
  if (start_index + index_offset_range > path_size) {
    return path_size - 1;
  } else {
    return start_index + index_offset_range - 1;
  }
}

// According to robot current position and the front pose,
// calculate the angle velocity and line velocity of the robot performing the arc motion.
CALCULATE_STATUS PurePursuit::calculate_vel(motion_pose pose,
    int target_index,
    motion_velocity & velcoity)
{
  motion_pose target_pose = path_[target_index];
  if (debug_) {
    std::cout << "PurePursuit  calculate_vel target_index:" << target_index << std::endl;
    std::cout << "current pose: (x:" << pose.x << ", y:" << pose.y << ", angle:" << pose.angle
              << ")" << std::endl;
    std::cout << "target pose: (x:" << target_pose.x << ", y:" << target_pose.y
              << ", angle:" << target_pose.angle << ")" << std::endl;
  }

  // calculate angle between target_pose and robot
  double tagert_pose_angle = calculate_pose_angle(pose, target_pose);
  double angle = AngleUtil::convert_angle_to_PI(tagert_pose_angle - pose.angle);
  double distance = calculate_pose_distance(pose, target_pose);
  if (debug_) {
    std::cout << "calculate_vel target_angle:" << tagert_pose_angle << ", pose_angle:" << pose.angle
              << ", angle:" << angle << ", distance:" << distance << std::endl;
  }

  if (distance > 5) {
    std::cerr << "calculate_vel error, distance > 5" << std::endl;
    velcoity.line_velocity = 0;
    velcoity.angle_velocity = 0;
    return CALCULATE_STATUS::ERROR;
  }

  // move to end position of path
  if ((distance < 0.01 + velcoity.line_velocity * 0.05f) && (target_index == path_.size() - 1)) {
    std::cout << "path end" << std::endl;
    velcoity.line_velocity = 0;
    velcoity.angle_velocity = 0;
    return CALCULATE_STATUS::END_PATH;
  }

  // check angle
  if (angle == 0) {
    velcoity.angle_velocity = 0;
    return CALCULATE_STATUS::ON_RUNNING;
  }
  if (std::fabs(angle) > (PI / 2.0f)) {
    std::cout << "angle to big, angle:" << angle << std::endl;
    velcoity.line_velocity = 0;
    velcoity.angle_velocity = 0;
    return CALCULATE_STATUS::ERROR;
  }

  double radius = (distance / 2.0f) / sin(angle);
  double angle_velocity = velcoity.line_velocity / radius;
  velcoity.angle_velocity = angle_velocity;
  if (debug_) {
    std::cout << "radius:" << radius << ", line_v:" << velcoity.line_velocity
              << ", angle_v:" << velcoity.angle_velocity << std::endl;
  }
  return CALCULATE_STATUS::ON_RUNNING;
}

// calculate the distance between two poses.
double PurePursuit::calculate_pose_distance(motion_pose pose1, motion_pose pose2)
{
  return sqrt(pow((pose2.x - pose1.x), 2) + pow((pose2.y - pose1.y), 2));
}

// calculate the angle between two poses.
double PurePursuit::calculate_pose_angle(motion_pose pose1, motion_pose pose2)
{
  return atan2(pose2.y - pose1.y, pose2.x - pose1.x);
}

}  // namespace motion_manager
}  // namespace qrb
