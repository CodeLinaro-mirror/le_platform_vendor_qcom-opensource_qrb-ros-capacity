// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_algorithm/motion_splitter.hpp"

namespace qrb
{
namespace motion_manager
{

MotionSplitter::MotionSplitter()
{
  std::cout << "MotionSplitter create" << std::endl;
}

MotionSplitter::~MotionSplitter()
{
  std::cout << "MotionSplitter destroy" << std::endl;
}

void MotionSplitter::split_motion(std::shared_ptr<MotionInfo> global_motion,
                                  motion_pose start_pose,
                                  std::map<int, std::shared_ptr<MotionInfo>>& local_motions,
                                  std::map<int, motion_pose>& local_start_pose)
{
  std::cout << "MotionSplitter split_motion" << std::endl;
  switch (global_motion->motion_type)
  {
  case MOTION_TYPE::ARC_MOTION:
    handle_motion_no_split(global_motion, start_pose, local_motions, local_start_pose);
    break;
  case MOTION_TYPE::CIRCLE_MOTION:
    handle_motion_no_split(global_motion, start_pose, local_motions, local_start_pose);
    break;
  case MOTION_TYPE::LINE_MOTION:
    handle_motion_no_split(global_motion, start_pose, local_motions, local_start_pose);
    break;
  case MOTION_TYPE::RECTANGLE_MOTION:
    handle_rectangle_motion_split(global_motion, start_pose, local_motions, local_start_pose);
    break;
  case MOTION_TYPE::ROTATION_MOTION:
    handle_motion_no_split(global_motion, start_pose, local_motions, local_start_pose);
    break;
  default:
    break;
  }
}

void MotionSplitter::handle_motion_no_split(
  std::shared_ptr<MotionInfo> global_motion,
  motion_pose start_pose,
  std::map<int, std::shared_ptr<MotionInfo>>& local_motions,
  std::map<int, motion_pose>& local_start_pose)
{
  std::cout << "MotionSplitter handle_motion_no_split" << std::endl;
  local_motions[0] = global_motion;
  local_start_pose[0] = start_pose;
}


/*
RectanglleMotion Split:

  0--> (start pose)
  8+++++++++++++++1++++++++++++++++2
  +                                +
  +                                +
  7                                3 -height-
  +                                +
  +                                +
  6+++++++++++++++5++++++++++++++++4
               -width-

local motion 1: Line motion: width
local motion 2: Rotation motion: PI/2
local motion 3: ine motion: height
local motion 4: Rotation motion: PI/2
local motion 5: Line motion: width
local motion 6: Rotation motion: PI/2
local motion 7: ine motion: height
local motion 8: Rotation motion: PI/2
*/

void MotionSplitter::handle_rectangle_motion_split(
  std::shared_ptr<MotionInfo> global_motion,
  motion_pose start_pose,
  std::map<int, std::shared_ptr<MotionInfo>>& local_motions,
  std::map<int, motion_pose>& local_start_pose)
{
  std::cout << "MotionSplitter handle_rectangle_motion_split" << std::endl;
  std::shared_ptr<RectangleMotionInfo> motion
      = std::dynamic_pointer_cast<RectangleMotionInfo>(global_motion);

  if (motion == nullptr) {
    std::cerr << "MotionSplitter rectangle motion convert error" << std::endl;
    return;
  }

  // path 1 Line Motion
  // LineMotionInfo motion1;
  std::shared_ptr<LineMotionInfo> motion1
      = std::make_shared<LineMotionInfo>();
  motion1->motion_type = MOTION_TYPE::LINE_MOTION;
  motion1->velocity_level = motion->velocity_level;
  motion1->distance = motion->width;
  local_motions[0] = motion1;
  local_start_pose[0] = start_pose;

  // path 2 Rotation Motion
  // RotationMotionInfo motion2;
  std::shared_ptr<RotationMotionInfo> motion2
      = std::make_shared<RotationMotionInfo>();
  motion2->motion_type = MOTION_TYPE::ROTATION_MOTION;
  motion2->velocity_level = motion->velocity_level;
  if (motion->direction) {
    motion2->angle = PI / 2.0f;
  } else {
    motion2->angle = - PI / 2.0f;
  }

  motion_pose start_pose2;
  start_pose2.x = start_pose.x + motion->width * cos(start_pose.angle);
  start_pose2.y = start_pose.y + motion->width * sin(start_pose.angle);
  start_pose2.angle = start_pose.angle;

  local_motions[1] = motion2;
  local_start_pose[1] = start_pose2;

  // path 3 Line Motion
  // LineMotionInfo motion3;
  std::shared_ptr<LineMotionInfo> motion3
      = std::make_shared<LineMotionInfo>();
  motion3->motion_type = MOTION_TYPE::LINE_MOTION;
  motion3->velocity_level = motion->velocity_level;
  motion3->distance = motion->height;

  motion_pose start_pose3;
  start_pose3.x = start_pose2.x;
  start_pose3.y = start_pose2.y;

  double angle3;
  if (motion->direction) {
    angle3 = start_pose2.angle + PI / 2.0f;
  } else {
    angle3 = start_pose2.angle - PI / 2.0f;
  }
  start_pose3.angle = AngleUtil::convert_angle_to_2PI(angle3);

  local_motions[2] = motion3;
  local_start_pose[2] = start_pose3;

  // path 4 Rotation Motion
  // RotationMotionInfo motion4;
  std::shared_ptr<RotationMotionInfo> motion4
      = std::make_shared<RotationMotionInfo>();
  motion4->motion_type = MOTION_TYPE::ROTATION_MOTION;
  motion4->velocity_level = motion->velocity_level;
  if (motion->direction) {
    motion4->angle = PI / 2.0f;
  } else {
    motion4->angle = - PI / 2.0f;
  }

  motion_pose start_pose4;
  start_pose4.x = start_pose3.x + motion->height * cos(start_pose3.angle);
  start_pose4.y = start_pose3.y + motion->height * sin(start_pose3.angle);
  start_pose4.angle = start_pose3.angle;

  local_motions[3] = motion4;
  local_start_pose[3] = start_pose4;

  // path 5 Line Motion
  // LineMotionInfo motion5;
  std::shared_ptr<LineMotionInfo> motion5
      = std::make_shared<LineMotionInfo>();
  motion5->motion_type = MOTION_TYPE::LINE_MOTION;
  motion5->velocity_level = motion->velocity_level;
  motion5->distance = motion->width;

  motion_pose start_pose5;
  start_pose5.x = start_pose4.x;
  start_pose5.y = start_pose4.y;

  double angle5;
  if (motion->direction) {
    angle5 = start_pose4.angle + PI / 2.0f;
  } else {
    angle5 = start_pose4.angle - PI / 2.0f;
  }
  start_pose5.angle = AngleUtil::convert_angle_to_2PI(angle5);

  local_motions[4] = motion5;
  local_start_pose[4] = start_pose5;

  // path 6 Rotation Motion
  // RotationMotionInfo motion6;
  std::shared_ptr<RotationMotionInfo> motion6
      = std::make_shared<RotationMotionInfo>();
  motion6->motion_type = MOTION_TYPE::ROTATION_MOTION;
  motion6->velocity_level = motion->velocity_level;
  if (motion->direction) {
    motion6->angle = PI / 2.0f;
  } else {
    motion6->angle = - PI / 2.0f;
  }

  motion_pose start_pose6;
  start_pose6.x = start_pose5.x + motion->width * cos(start_pose5.angle);
  start_pose6.y = start_pose5.y + motion->width * sin(start_pose5.angle);
  start_pose6.angle = start_pose5.angle;

  local_motions[5] = motion6;
  local_start_pose[5] = start_pose6;

  // path 7 Line Motion
  // LineMotionInfo motion7;
  std::shared_ptr<LineMotionInfo> motion7
      = std::make_shared<LineMotionInfo>();
  motion7->motion_type = MOTION_TYPE::LINE_MOTION;
  motion7->velocity_level = motion->velocity_level;
  motion7->distance = motion->height;

  motion_pose start_pose7;
  start_pose7.x = start_pose6.x;
  start_pose7.y = start_pose6.y;

  double angle7;
  if (motion->direction) {
    angle7 = start_pose6.angle + PI / 2.0f;
  } else {
    angle7 = start_pose6.angle - PI / 2.0f;
  }
  start_pose7.angle = AngleUtil::convert_angle_to_2PI(angle7);

  local_motions[6] = motion7;
  local_start_pose[6] = start_pose7;

  // path 8 Rotation Motion
  // RotationMotionInfo motion8;
  std::shared_ptr<RotationMotionInfo> motion8
      = std::make_shared<RotationMotionInfo>();
  motion8->motion_type = MOTION_TYPE::ROTATION_MOTION;
  motion8->velocity_level = motion->velocity_level;
  if (motion->direction) {
    motion8->angle = PI / 2.0f;
  } else {
    motion8->angle = - PI / 2.0f;
  }

  motion_pose start_pose8;
  start_pose8.x = start_pose7.x + motion->height * cos(start_pose7.angle);
  start_pose8.y = start_pose7.y + motion->height * sin(start_pose7.angle);
  start_pose8.angle = start_pose7.angle;

  local_motions[7] = motion8;
  local_start_pose[7] = start_pose8;
}

}  // namespace motion_manager
}  // namespace qrb
