// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_planner/planner_controller.hpp"

namespace qrb
{
namespace motion_manager
{

PlannerController::PlannerController(std::shared_ptr<ConfigManager> config_manager)
  : config_manager_(config_manager)
{
  std::cout << "PlannerController  create" << std::endl;
  current_pose_.x = 0;
  current_pose_.y = 0;
  current_pose_.angle = 0;
}

PlannerController::~PlannerController()
{
  std::cout << "PlannerController  destroy" << std::endl;
}

bool PlannerController::create_planner(std::shared_ptr<MotionInfo> motion)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::cout << "PlannerController  create_planner" << std::endl;
  if (config_manager_->get_robot_mode() == ROBOT_MODE::DIFFERENTIAL_DRIVE) {
    current_planner_ = std::shared_ptr<GlobalMotionPlanner>(
        new GlobalMotionPlanner(vel_cb_, motion_end_cb_, path_cb_, current_pose_, config_manager_));
    current_planner_->start_motion_planning(motion);
    return true;
  } else {
    std::cerr << "not support robot mode" << std::endl;
    // TODO
    return false;
  }
  return false;
}

bool PlannerController::destroy_planner()
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::cout << "PlannerController  destroy_planner" << std::endl;
  current_planner_->stop_motion_planning();
  current_planner_ = nullptr;
  return true;
}

void PlannerController::update_pose(motion_pose pose)
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_pose_ = pose;
  if (current_planner_ != nullptr) {
    current_planner_->update_pose(pose);
  }
}

void PlannerController::register_velocity_callback(velocity_callback_func_t vel_cb)
{
  std::cout << "PlannerController  register_velocity_callback" << std::endl;
  vel_cb_ = vel_cb;
}

void PlannerController::register_motion_end_callback(motion_end_callback_func_t motion_end_cb)
{
  std::cout << "PlannerController  register_motion_end_callback" << std::endl;
  motion_end_cb_ = motion_end_cb;
}

void PlannerController::register_path_callback(path_callback_func_t path_cb)
{
  std::cout << "PlannerController  register_path_callback" << std::endl;
  path_cb_ = path_cb;
}

}  // namespace motion_manager
}  // namespace qrb