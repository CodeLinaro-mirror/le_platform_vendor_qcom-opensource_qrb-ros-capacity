// Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_robot_base/robot_base/parameter_controller.hpp"

#include <bits/stdint-uintn.h>

#include <algorithm>
#include <array>
#include <iterator>
#include <utility>

#include "qrb_robot_base_manager/parameter_manager.hpp"

namespace qrb_ros
{
namespace robot_base
{
using ParameterManager = qrb::robot_base_manager::ParameterManager;

ParameterController::ParameterController(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

void ParameterController::load_parameters()
{
  RCLCPP_INFO(node_->get_logger(), "ParameterController: load parameters start...");
  // load car parameters
  car_param_.model =
      qrb::robot_base_manager::CarModel(node_->declare_parameter<uint8_t>("car_model", 0));
  car_param_.kinematic = qrb::robot_base_manager::KinematicModel(
      node_->declare_parameter<uint8_t>("car_kinematic_model", 0));
  car_param_.wheel_perimeter = node_->declare_parameter<float>("car_wheel_perimeter", 0.334);
  car_param_.wheel_space = node_->declare_parameter<float>("car_wheel_space", 0.250);

  // load motion parameters
  motion_param_.max_speed = node_->declare_parameter<float>("motion_max_speed", 1.0);
  motion_param_.max_angle_speed = node_->declare_parameter<float>("motion_max_angle_speed", 1.5);
  motion_param_.max_position_dist =
      node_->declare_parameter<float>("motion_max_position_distance", 0.5);
  motion_param_.max_position_angle =
      node_->declare_parameter<float>("motion_max_position_angle", 0.5);
  motion_param_.max_position_line_speed =
      node_->declare_parameter<float>("motion_max_position_line_speed", 60);
  motion_param_.max_position_angle_speed =
      node_->declare_parameter<float>("motion_max_position_angle_speed", 11);
  motion_param_.odom_frequency = node_->declare_parameter<int>("motion_odom_frequency", 50);

  node_->declare_parameter(
      "motion_pid_speed", rclcpp::ParameterValue(std::vector<float>{ 400, 200, 0 }));
  auto pid = node_->get_parameter("motion_pid_speed").as_double_array();
  std::copy(std::begin(pid), std::end(pid), motion_param_.pid_speed);

  node_->declare_parameter(
      "motion_pid_position", rclcpp::ParameterValue(std::vector<float>{ 400, 200, 0 }));
  pid = node_->get_parameter("motion_pid_position").as_double_array();
  std::copy(std::begin(pid), std::end(pid), motion_param_.pid_position);

  // load sensors parameters
  sensor_param_.imu_enable = node_->declare_parameter<bool>("imu_enable", false) ? 1 : 0;
  sensor_param_.ultra_enable = node_->declare_parameter<bool>("ultra_enable", true) ? 1 : 0;
  sensor_param_.ultra_quantity = node_->declare_parameter<uint8_t>("ultra_quantity", 5);

  // load remote controller parameters
  rc_param_.rc_enable = node_->declare_parameter<bool>("rc_enable", true) ? 1 : 0;
  rc_param_.max_speed = node_->declare_parameter<float>("rc_max_speed", 0.8);
  rc_param_.max_angle_speed = node_->declare_parameter<float>("rc_max_angle_speed", 2.0);

  // load scale parameters
  node_->declare_parameter("scale_speed", rclcpp::ParameterValue(std::vector<float>{ 1, 1 }));
  node_->declare_parameter("scale_position", rclcpp::ParameterValue(std::vector<float>{ 1, 1 }));
  node_->declare_parameter("scale_speed_odom", rclcpp::ParameterValue(std::vector<float>{ 1, 1 }));
  node_->declare_parameter(
      "scale_position_odom", rclcpp::ParameterValue(std::vector<float>{ 1, 1 }));
  auto scale_speed = node_->get_parameter("scale_speed").as_double_array();
  auto scale_position = node_->get_parameter("scale_position").as_double_array();
  auto scale_speed_odom = node_->get_parameter("scale_speed_odom").as_double_array();
  auto scale_position_odom = node_->get_parameter("scale_position_odom").as_double_array();

  std::copy(std::begin(scale_speed), std::end(scale_speed), scale_param_.speed);
  std::copy(std::begin(scale_position), std::end(scale_position), scale_param_.position);
  std::copy(std::begin(scale_speed_odom), std::end(scale_speed_odom), scale_param_.speed_odom);
  std::copy(
      std::begin(scale_position_odom), std::end(scale_position_odom), scale_param_.position_odom);

  // load obstacle avoidance parameters
  oba_param_.bottom_dist = node_->declare_parameter<float>("oba_bottom_distance", 0.05);
  oba_param_.side_dist = node_->declare_parameter<float>("oba_side_distance", 0.15);
  oba_param_.front_dist = node_->declare_parameter<float>("oba_front_distance", 0.15);

  RCLCPP_INFO(node_->get_logger(), "ParameterController: load parameters end");
}

bool ParameterController::download_parameters()
{
  if (!ParameterManager::get_instance().set_car_parameter(car_param_) ||
      !ParameterManager::get_instance().set_motion_parameter(motion_param_) ||
      !ParameterManager::get_instance().set_sensor_parameter(sensor_param_) ||
      !ParameterManager::get_instance().set_remote_controller_parameter(rc_param_) ||
      !ParameterManager::get_instance().set_scale_parameter(scale_param_) ||
      !ParameterManager::get_instance().set_obstacle_avoidance_parameter(oba_param_) ||
      !ParameterManager::get_instance().apply_parameters()) {
    return false;
  }
  return true;
}

}  // namespace robot_base
}  // namespace qrb_ros