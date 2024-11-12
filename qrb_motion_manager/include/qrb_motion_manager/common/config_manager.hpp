// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__CONFIG_MANAGER_HPP_
#define QRB_MOTION_MANAGER__CONFIG_MANAGER_HPP_

#define CONFIG_FILE_PATH ("/etc/motion_manager_config.conf")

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
  void init();
  bool parse_config_file();

  ROBOT_MODE robot_mode_ = ROBOT_MODE::DIFFERENTIAL_DRIVE;
  double line_velocity_max_;
  double line_velocity_min_;
  double angle_velocity_max_;
  double angle_velocity_min_;
  double line_velocity_low_;
  double line_velocity_medium_;
  double line_velocity_fast_;
  double angle_velocity_low_;
  double angle_velocity_medium_;
  double angle_velocity_fast_;

  // splitter unit
  double line_unit_;
  double angle_unit_;

  double purepursuit_front_distacne_;

  bool planner_debug_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__CONFIG_MANAGER_HPP_