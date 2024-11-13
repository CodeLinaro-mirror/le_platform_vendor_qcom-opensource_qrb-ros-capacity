// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/common/config_manager.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <iostream>
#include <mutex>

namespace qrb
{
namespace motion_manager
{

ConfigManager::ConfigManager()
{
  std::cout << "ConfigManager  create" << std::endl;
  if (!parse_config_file()) {
    reset();
  }
}

ConfigManager::~ConfigManager()
{
  std::cout << "ConfigManager  destroy" << std::endl;
}

void ConfigManager::reset()
{
  robot_mode_ = ROBOT_MODE::DIFFERENTIAL_DRIVE;

  line_velocity_max_ = 0.5f;
  line_velocity_min_ = 0.2f;
  angle_velocity_max_ = 0.5f;
  angle_velocity_min_ = 0.2f;

  line_velocity_low_ = 0.2f;
  angle_velocity_low_ = 0.2f;

  line_velocity_medium_ = 0.3f;
  angle_velocity_medium_ = 0.3f;

  line_velocity_fast_ = 0.4f;
  angle_velocity_fast_ = 0.4f;

  line_unit_ = 0.005f;
  angle_unit_ = 0.005f;

  planner_debug_ = true;

  std::cout << "reset config value. line_velocity_max:" << line_velocity_max_
            << "; line_velocity_min:" << line_velocity_min_
            << "; angle_velocity_max:" << angle_velocity_max_
            << "; angle_velocity_min:" << angle_velocity_min_
            << "; line_velocity_low:" << line_velocity_low_
            << "; angle_velocity_low:" << angle_velocity_low_
            << "; line_velocity_medium:" << line_velocity_medium_
            << "; angle_velocity_medium:" << angle_velocity_medium_
            << "; line_velocity_fast:" << line_velocity_fast_
            << "; angle_velocity_fast:" << angle_velocity_fast_ << "; line_unit:" << line_unit_
            << "; angle_unit:" << angle_unit_ << "; planner_debug:" << planner_debug_ << std::endl;
}

bool ConfigManager::parse_config_file()
{
  std::cout << "ConfigManager parse_config_file, config file:" << CONFIG_FILE_PATH << std::endl;
  try {
    YAML::Node config = YAML::LoadFile(CONFIG_FILE_PATH);

    if (!config) {
      std::cout << "there is no motion_manager_config conf file, please check it" << std::endl;
      std::cout << "file path: " << CONFIG_FILE_PATH << std::endl;
      return false;
    }

    if (config["robot_mode"]) {
      std::string mode = config["robot_mode"].as<std::string>();
      if ("differential_drive" == mode) {
        robot_mode_ = ROBOT_MODE::DIFFERENTIAL_DRIVE;
        std::cout << "robot_mode is differential_drive" << std::endl;
      } else {
        std::cerr << "not support robot mode" << std::endl;
        return false;
      }
    }

    if (config["angle_unit"]) {
      angle_unit_ = config["angle_unit"].as<double>();
      std::cout << "angle_unit: " << angle_unit_ << std::endl;
      if (angle_unit_ <= 0) {
        std::cerr << "angle_unit config value is invalid" << std::endl;
        return false;
      }
    }

    if (config["line_unit"]) {
      line_unit_ = config["line_unit"].as<double>();
      std::cout << "line_unit: " << line_unit_ << std::endl;
      if (angle_unit_ <= 0) {
        std::cerr << "line_unit config value is invalid" << std::endl;
        return false;
      }
    }

    if (config["velocity_limit_list"]) {
      YAML::Node velocity_limits = config["velocity_limit_list"];
      line_velocity_max_ = velocity_limits["line_velocity_max"].as<double>();
      line_velocity_min_ = velocity_limits["line_velocity_min"].as<double>();
      angle_velocity_max_ = velocity_limits["angle_velocity_max"].as<double>();
      angle_velocity_min_ = velocity_limits["angle_velocity_min"].as<double>();
      std::cout << "line_velocity_max: " << line_velocity_max_ << std::endl;
      std::cout << "line_velocity_min: " << line_velocity_min_ << std::endl;
      std::cout << "angle_velocity_max: " << angle_velocity_max_ << std::endl;
      std::cout << "angle_velocity_min: " << angle_velocity_min_ << std::endl;

      if ((line_velocity_min_ > line_velocity_max_) || (line_velocity_min_ < 0) ||
          (line_velocity_max_ < 0) || (angle_velocity_min_ > angle_velocity_max_) ||
          (angle_velocity_min_ < 0) || (angle_velocity_max_ < 0)) {
        std::cerr << "velocity limit config value is invalid" << std::endl;
        return false;
      }
    }

    if (config["velocity_low_list"]) {
      YAML::Node velocity_low_list = config["velocity_low_list"];
      line_velocity_low_ = velocity_low_list["line_velocity"].as<double>();
      angle_velocity_low_ = velocity_low_list["angle_velocity"].as<double>();
      std::cout << "line_velocity_low: " << line_velocity_low_ << std::endl;
      std::cout << "angle_velocity_low: " << angle_velocity_low_ << std::endl;

      if (!check_velocity_validity(line_velocity_low_, angle_velocity_low_)) {
        std::cerr << "low velocity config value is invalid" << std::endl;
        return false;
      }
    }

    if (config["velocity_medium_list"]) {
      YAML::Node velocity_medium_list = config["velocity_medium_list"];
      line_velocity_medium_ = velocity_medium_list["line_velocity"].as<double>();
      angle_velocity_medium_ = velocity_medium_list["angle_velocity"].as<double>();
      std::cout << "line_velocity_medium: " << line_velocity_medium_ << std::endl;
      std::cout << "angle_velocity_medium: " << angle_velocity_medium_ << std::endl;

      if (!check_velocity_validity(line_velocity_medium_, angle_velocity_medium_)) {
        std::cerr << "medium velocity config value is invalid" << std::endl;
        return false;
      }
    }

    if (config["velocity_fast_list"]) {
      YAML::Node velocity_fast_list = config["velocity_fast_list"];
      line_velocity_fast_ = velocity_fast_list["line_velocity"].as<double>();
      angle_velocity_fast_ = velocity_fast_list["angle_velocity"].as<double>();
      std::cout << "line_velocity_fast: " << line_velocity_fast_ << std::endl;
      std::cout << "angle_velocity_fast: " << angle_velocity_fast_ << std::endl;

      if (!check_velocity_validity(line_velocity_fast_, angle_velocity_fast_)) {
        std::cerr << "fast velocity config value is invalid" << std::endl;
        return false;
      }
    }

    if ((line_velocity_low_ > line_velocity_medium_) ||
        (line_velocity_low_ > line_velocity_fast_) ||
        (line_velocity_medium_ > line_velocity_fast_) ||
        (angle_velocity_low_ > angle_velocity_medium_) ||
        (angle_velocity_low_ > angle_velocity_fast_) ||
        (angle_velocity_medium_ > angle_velocity_fast_)) {
      std::cerr << "velocity level config value is invalid" << std::endl;
      return false;
    }

    if (config["planner_debug"]) {
      planner_debug_ = config["planner_debug"].as<bool>();
      std::cout << "planner_debug: " << planner_debug_ << std::endl;
    }
  } catch (const std::exception & e) {
    std::cerr << "parse yaml file failed" << std::endl;
    return false;
  }
  return true;
}

bool ConfigManager::check_velocity_validity(double line_velocity, double angle_velocity)
{
  if ((line_velocity_min_ > line_velocity) || (angle_velocity_min_ > angle_velocity) ||
      (line_velocity > line_velocity_max_) || (angle_velocity > angle_velocity_max_) ||
      (line_velocity < 0) || (angle_velocity < 0)) {
    return false;
  }
  return true;
}

double ConfigManager::get_line_velocity(VELOCITY_LEVEL level)
{
  switch (level) {
    case VELOCITY_LEVEL::FAST_SPEED:
      return line_velocity_fast_;
    case VELOCITY_LEVEL::MEDIUM_SPEED:
      return line_velocity_medium_;
    case VELOCITY_LEVEL::SLOW_SPEED:
      return line_velocity_low_;
    default:
      return line_velocity_low_;
  }
}

double ConfigManager::get_angle_velocity(VELOCITY_LEVEL level)
{
  switch (level) {
    case VELOCITY_LEVEL::FAST_SPEED:
      return angle_velocity_fast_;
    case VELOCITY_LEVEL::MEDIUM_SPEED:
      return angle_velocity_medium_;
    case VELOCITY_LEVEL::SLOW_SPEED:
      return angle_velocity_low_;
    default:
      return angle_velocity_low_;
  }
}

double ConfigManager::get_line_velocity_max()
{
  return line_velocity_max_;
}

double ConfigManager::get_line_velocity_min()
{
  return line_velocity_min_;
}

double ConfigManager::get_angle_velocity_max()
{
  return angle_velocity_max_;
}

double ConfigManager::get_angle_velocity_min()
{
  return angle_velocity_min_;
}

ROBOT_MODE ConfigManager::get_robot_mode()
{
  return robot_mode_;
}

double ConfigManager::get_line_unit()
{
  return line_unit_;
}

double ConfigManager::get_angle_unit()
{
  return angle_unit_;
}

double ConfigManager::get_front_distance(VELOCITY_LEVEL level)
{
  auto line_velocity = get_line_velocity(level);
  return line_velocity * 0.6f;
}

bool ConfigManager::get_planner_debug()
{
  return planner_debug_;
}

}  // namespace motion_manager
}  // namespace qrb
