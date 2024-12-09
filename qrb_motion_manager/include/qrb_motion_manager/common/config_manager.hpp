// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__CONFIG_MANAGER_HPP_
#define QRB_MOTION_MANAGER__CONFIG_MANAGER_HPP_

#define CONFIG_FILE_PATH ("/opt/qcom/qirf-sdk/etc/motion_manager_config.conf")

#include <exception>
#include <memory>
#include <string>

#include "qrb_motion_manager/common/common.hpp"

namespace qrb
{
namespace motion_manager
{

enum class ROBOT_MODE : int
{
  DIFFERENTIAL_DRIVE = 0,
};

class ConfigManager
{
public:
  explicit ConfigManager();

  ~ConfigManager();

  double get_line_velocity(VELOCITY_LEVEL level);

  double get_angle_velocity(VELOCITY_LEVEL level);

  double get_line_velocity_max();

  double get_line_velocity_min();

  double get_angle_velocity_max();

  double get_angle_velocity_min();

  ROBOT_MODE get_robot_mode();

  double get_line_unit();

  double get_angle_unit();

  double get_front_distance(VELOCITY_LEVEL level);

  bool get_planner_debug();

private:
  void reset();
  bool parse_config_file();
  bool check_velocity_validity(double line_velocity, double angle_velocity);

  ROBOT_MODE robot_mode_ = ROBOT_MODE::DIFFERENTIAL_DRIVE;
  double line_velocity_max_ = 0.5f;
  double line_velocity_min_ = 0.2f;
  double angle_velocity_max_ = 0.5f;
  double angle_velocity_min_ = 0.2f;
  double line_velocity_low_ = 0.2f;
  double line_velocity_medium_ = 0.3f;
  double line_velocity_fast_ = 0.4f;
  double angle_velocity_low_ = 0.2f;
  double angle_velocity_medium_ = 0.3f;
  double angle_velocity_fast_ = 0.4f;

  // splitter unit
  double line_unit_ = 0.005f;
  double angle_unit_ = 0.005f;

  bool planner_debug_ = true;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__CONFIG_MANAGER_HPP_