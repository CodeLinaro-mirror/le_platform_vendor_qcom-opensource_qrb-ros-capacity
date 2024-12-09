// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__COMMON_HPP_
#define QRB_MOTION_MANAGER__COMMON_HPP_

#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

namespace qrb
{
namespace motion_manager
{

const double PI = 3.14159f;

enum class VELOCITY_LEVEL : int
{
  SLOW_SPEED = 0,
  MEDIUM_SPEED,
  FAST_SPEED,
};

enum class MOTION_TYPE : int
{
  ARC_MOTION = 0,
  CIRCLE_MOTION = 1,
  LINE_MOTION = 2,
  RECTANGLE_MOTION = 3,
  ROTATION_MOTION = 4,
};

enum class ABNORMAL_TYPE : int
{
  NAVIGATION = 0,
  LOW_POWER = 1,
  CHARGING = 2,
  DIAGNOSTIC = 3,
};

enum class COMMAND_STATUS : int
{
  START_FAILED = 0,
  ON_START = 1,
  END = 2,
};

typedef struct
{
  double x;      // x coordinate of point
  double y;      // y coordinate of point
  double angle;  // angle of point, unit: degree
} motion_pose;

typedef struct
{
  double line_velocity;
  double angle_velocity;
} motion_velocity;

enum class PATH_TYPE : int
{
  PLANNING_PATH = 0,
  TRACING_PATH,
};

enum class MACHINE_STATE : int
{
  IDLE = 0,
  ON_MOTION = 1,
  ABNORMAL = 2,
};

class MotionInfo
{
public:
  MOTION_TYPE motion_type;
  VELOCITY_LEVEL velocity_level;
  virtual void to_string(){};
};

class ArcMotionInfo : public qrb::motion_manager::MotionInfo
{
public:
  double radius;
  double angle;

  void to_string() {}
};

class CircleMotionInfo : public qrb::motion_manager::MotionInfo
{
public:
  double radius;
  int lap_num;
  bool direction;

  void to_string() {}
};

class LineMotionInfo : public qrb::motion_manager::MotionInfo
{
public:
  double distance;

  void to_string() {}
};

class RotationMotionInfo : public qrb::motion_manager::MotionInfo
{
public:
  double angle;

  void to_string() {}
};

class RectangleMotionInfo : public qrb::motion_manager::MotionInfo
{
public:
  double width;
  double height;
  bool direction;

  void to_string() {}
};

class StringUtil
{
public:
  static std::string motion_type_to_string(MOTION_TYPE type)
  {
    std::string message;
    switch ((MOTION_TYPE)type) {
      case MOTION_TYPE::ARC_MOTION:
        message = "ArcMotion";
        break;
      case MOTION_TYPE::CIRCLE_MOTION:
        message = "CircleMotion";
        break;
      case MOTION_TYPE::LINE_MOTION:
        message = "LineMotion";
        break;
      case MOTION_TYPE::RECTANGLE_MOTION:
        message = "RectangleMotion";
        break;
      case MOTION_TYPE::ROTATION_MOTION:
        message = "RotationMotion";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string abnormal_type_to_string(ABNORMAL_TYPE type)
  {
    std::string message;
    switch ((ABNORMAL_TYPE)type) {
      case ABNORMAL_TYPE::CHARGING:
        message = "Changing";
        break;
      case ABNORMAL_TYPE::DIAGNOSTIC:
        message = "Diagnostic";
        break;
      case ABNORMAL_TYPE::LOW_POWER:
        message = "LowPower";
        break;
      case ABNORMAL_TYPE::NAVIGATION:
        message = "Navigation";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string machine_state_to_string(MACHINE_STATE state)
  {
    std::string message;
    switch (state) {
      case MACHINE_STATE::IDLE:
        message = "IDLE";
        break;
      case MACHINE_STATE::ON_MOTION:
        message = "ON_MOTION";
        break;
      case MACHINE_STATE::ABNORMAL:
        message = "ABNORMAL";
        break;
      default:
        message = "Invalid State";
        break;
    }
    return message;
  }
};

class AngleUtil
{
public:
  // convert angle to [0 ~ 2PI]
  static double convert_angle_to_2PI(double angle)
  {
    auto new_angle = std::fmod(angle, 2.0f * PI);
    if (new_angle < 0) {
      new_angle += 2.0f * PI;
    }

    return new_angle;
  }

  // convert angle to [-PI ~ PI]
  static double convert_angle_to_PI(double angle)
  {
    auto new_angle = std::fmod(angle, 2.0f * PI);
    if (new_angle > PI) {
      new_angle -= 2.0f * PI;
    } else if (new_angle < -PI) {
      new_angle += 2.0f * PI;
    }
    return new_angle;
  }
};

// ================= motion mananger callback ======================
typedef std::function<void(bool on_motion)> motion_status_callback_func_t;
typedef std::function<void(int request_id, MOTION_TYPE type, COMMAND_STATUS status)>
    motion_command_callabck_func_t;

// ================= motion machine callback ======================
typedef std::function<void(int request_id, MOTION_TYPE type, COMMAND_STATUS status)>
    machine_command_callback_func_t;

// ================= motion planner callback ======================
typedef std::function<void(motion_velocity velocity)> velocity_callback_func_t;
typedef std::function<void()> motion_end_callback_func_t;
typedef std::function<void(std::vector<motion_pose> path, PATH_TYPE type)> path_callback_func_t;

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__COMMON_HPP_