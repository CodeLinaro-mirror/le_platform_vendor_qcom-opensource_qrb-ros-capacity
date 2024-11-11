// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_service.hpp"

namespace qrb
{
namespace motion_manager
{

static std::shared_ptr<MotionService> singleton = nullptr;

std::shared_ptr<MotionService> MotionService::get_instance()
{
  if (singleton == nullptr) {
    singleton = std::shared_ptr<MotionService>(new MotionService());
  }
  return singleton;
}

MotionService::MotionService()
{
  std::cout << "MotionService  create" << std::endl;
  init();
}

MotionService::~MotionService()
{
  std::cout << "MotionService  destroy" << std::endl;
}

// ============Register callback APIs=============
void MotionService::register_velocity_callback(velocity_callback_func_t velocity_cb)
{
  motion_manager_->register_velocity_callback(velocity_cb);
}

void MotionService::register_motion_status_callback(motion_status_callback_func_t status_cb)
{
  motion_manager_->register_motion_status_callback(status_cb);
}

void MotionService::register_motion_command_callback(motion_command_callabck_func_t command_cb)
{
  motion_manager_->register_motion_command_callback(command_cb);
}

void MotionService::register_path_callback(path_callback_func_t path_cb)
{
  motion_manager_->register_path_callback(path_cb);
}

// =============Request motion APIs=============
int MotionService::request_arc_motion(VELOCITY_LEVEL velocity, double radius, double angle)
{
  return motion_manager_->request_arc_motion(velocity, radius, angle);
}

int MotionService::request_circle_motion(VELOCITY_LEVEL velocity, double radius, int lap_num,
                                         bool direction)
{
  return motion_manager_->request_circle_motion(velocity, radius, lap_num, direction);
}

int MotionService::request_line_motion(VELOCITY_LEVEL velocity, double distance)
{
  return motion_manager_->request_line_motion(velocity, distance);
}

int MotionService::request_rectangle_motion(VELOCITY_LEVEL velocity, double width, double height,
                                            bool direction)
{
  return motion_manager_->request_rectangle_motion(velocity, width, height, direction);
}

int MotionService::request_rotation_motion(VELOCITY_LEVEL velocity, double angle)
{
  return motion_manager_->request_rotation_motion(velocity, angle);
}

bool MotionService::request_stop_motion(int request_id)
{
  return motion_manager_->request_stop_motion(request_id);
}

// ================Update pose APIs==============
void MotionService::update_pose(motion_pose pose)
{
  motion_manager_->update_pose(pose);
}

// ================Update state APIs=================
void MotionService::update_navigation_status(bool status)
{
  status_monitor_->update_navigation_status(status);
}

void MotionService::update_low_power_status(bool status)
{
  status_monitor_->update_low_power_status(status);
}

void MotionService::update_charging_status(bool status)
{
  status_monitor_->update_charging_status(status);
}

void MotionService::update_diagnostic_status(bool status)
{
  status_monitor_->update_diagnostic_status(status);
}

void MotionService::init()
{
  std::cout << "MotionService  init" << std::endl;
  config_manager_ = std::make_shared<ConfigManager>();
  planner_ = std::make_shared<PlannerController>(config_manager_);
  machine_ = std::make_shared<MotionMachine>(planner_);
  status_monitor_ = std::make_shared<StatusMonitor>(machine_);
  motion_manager_ =
    std::make_shared<MotionManager>(machine_, planner_, status_monitor_, config_manager_);
}

}  // namespace motion_manager
}  // namespace qrb