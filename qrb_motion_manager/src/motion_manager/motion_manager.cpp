// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_manager/motion_manager.hpp"

namespace qrb
{
namespace motion_manager
{

MotionManager::MotionManager(std::shared_ptr<MotionMachine> machine,
    std::shared_ptr<PlannerController> planner,
    std::shared_ptr<StatusMonitor> status_monitor,
    std::shared_ptr<ConfigManager> config_manager)
  : machine_(machine)
  , planner_(planner)
  , status_monitor_(status_monitor)
  , config_manager_(config_manager)
{
  std::cout << "MotionManager  create" << std::endl;
  // register machine state callback
  state_change_callback_func_t state_callback = [&](MACHINE_STATE old_state,
                                                    MACHINE_STATE current_state) {
    receive_state_change(old_state, current_state);
  };
  machine_->register_state_change_callback(state_callback);
}

MotionManager::~MotionManager()
{
  std::cout << "MotionManager  destroy" << std::endl;
}

// ========================== register callback==========================
void MotionManager::register_velocity_callback(velocity_callback_func_t velocity_cb)
{
  std::cout << "MotionManager  register_velocity_callback" << std::endl;
  planner_->register_velocity_callback(velocity_cb);
}

void MotionManager::register_motion_status_callback(motion_status_callback_func_t status_cb)
{
  std::cout << "MotionManager  register_motion_status_callback" << std::endl;
  motion_status_cb_.push_back(status_cb);
}

void MotionManager::register_motion_command_callback(motion_command_callabck_func_t command_cb)
{
  std::cout << "MotionManager  register_motion_command_callback" << std::endl;
  motion_command_cb_.push_back(command_cb);
}

void MotionManager::register_path_callback(path_callback_func_t path_cb)
{
  std::cout << "MotionManager  register_path_callback" << std::endl;
  planner_->register_path_callback(path_cb);
}

// ========================== notify callback==========================
void MotionManager::receive_state_change(MACHINE_STATE old_state, MACHINE_STATE current_state)
{
  std::cout << "MotionManager  receive_state_change old_state:"
            << StringUtil::machine_state_to_string(old_state)
            << ", current_state:" << StringUtil::machine_state_to_string(current_state)
            << std::endl;

  bool on_motion = false;
  if (current_state == MACHINE_STATE::IDLE) {
    machine_on_idle_ = true;
  } else if (current_state == MACHINE_STATE::ON_MOTION) {
    machine_on_idle_ = false;
    on_motion = true;
  } else {
    machine_on_idle_ = false;
  }

  notify_motion_status(on_motion);
}

void MotionManager::notify_motion_velocity(motion_velocity velocity)
{
  std::cout << "MotionManager  notify_motion_velocity" << std::endl;
  for (auto it : motion_velocity_cb_) {
    it(velocity);
  }
}

void MotionManager::notify_motion_status(bool on_motion)
{
  std::cout << "MotionManager  notify_motion_status" << std::endl;
  for (auto it : motion_status_cb_) {
    it(on_motion);
  }
}

void MotionManager::notify_command_status(int request_id, MOTION_TYPE type, COMMAND_STATUS status)
{
  std::cout << "MotionManager  notify_command_status, request_id:" << request_id << std::endl;

  if (status == COMMAND_STATUS::ON_START) {
    current_request_id = request_id;
    std::cout << "motion start to run, current_request_id:" << current_request_id << std::endl;
  } else if (status == COMMAND_STATUS::END) {
    std::cout << "motion end to run, current_request_id:" << current_request_id << std::endl;
  }

  for (auto it : motion_command_cb_) {
    it(request_id, type, status);
  }
}

void MotionManager::send_machine_command(int request_id, std::shared_ptr<MotionInfo> motion)
{
  std::cout << "MotionManager  send_machine_command request_id:" << request_id << std::endl;
  machine_command_callback_func_t machine_command_callback = [&](int id, MOTION_TYPE type,
                                                                 COMMAND_STATUS status) {
    notify_command_status(id, type, status);
  };
  machine_->process_motion_start_command(motion, request_id, machine_command_callback);
}

// ========================== request motion ==========================
int MotionManager::request_arc_motion(VELOCITY_LEVEL velocity, double radius, double angle)
{
  std::cout << "MotionManager  request_arc_motion" << std::endl;
  // check navigation
  if (status_monitor_->get_navigation_status()) {
    std::cout << "navigation is running, request motion failed" << std::endl;
    return 0;
  }

  // check motion_status
  if (!machine_on_idle_) {
    std::cout << "machine state is not idle, request motion failed" << std::endl;
    return 0;
  }

  if (std::fabs(angle) > 2.0f * PI) {
    angle = std::fmod(angle, 2.0f * PI);
  }
  std::cout << "angle:" << angle << std::endl;

  if (radius <= 0) {
    std::cerr << "arc motion radius parameter error" << std::endl;
    return 0;
  } else {
    auto line_velocity = config_manager_->get_line_velocity(velocity);
    auto angle_velocity = line_velocity / radius;
    if (angle_velocity < config_manager_->get_angle_velocity_min() ||
        angle_velocity > config_manager_->get_angle_velocity_max()) {
      std::cerr << "arc motion velocity parameters error" << std::endl;
      return 0;
    }
  }

  auto arc_motion_info = std::make_shared<ArcMotionInfo>();
  arc_motion_info->motion_type = MOTION_TYPE::ARC_MOTION;
  arc_motion_info->velocity_level = velocity;
  arc_motion_info->radius = radius;
  arc_motion_info->angle = angle;

  // send Command to Machine
  int request_id = generate_request_id();
  send_machine_command(request_id, arc_motion_info);
  return request_id;
}

int MotionManager::request_circle_motion(VELOCITY_LEVEL velocity,
    double radius,
    int lap_num,
    bool direction)
{
  std::cout << "MotionManager  request_circle_motion" << std::endl;

  // check navigation
  if (status_monitor_->get_navigation_status()) {
    std::cout << "navigation is running, request motion failed" << std::endl;
    return 0;
  }

  // check motion_status
  if (!machine_on_idle_) {
    std::cout << "machine state is not idle, request motion failed" << std::endl;
    return 0;
  }

  // check motion parameters
  if (lap_num <= 0 || radius <= 0) {
    std::cerr << "circle motion parameter error" << std::endl;
    return 0;
  } else {
    auto line_velocity = config_manager_->get_line_velocity(velocity);
    auto angle_velocity = line_velocity / radius;
    if (angle_velocity < config_manager_->get_angle_velocity_min() ||
        angle_velocity > config_manager_->get_angle_velocity_max()) {
      std::cerr << "circle motion velocity parameters error" << std::endl;
      return 0;
    }
  }

  auto circle_motion_info = std::make_shared<CircleMotionInfo>();
  circle_motion_info->motion_type = MOTION_TYPE::CIRCLE_MOTION;
  circle_motion_info->velocity_level = velocity;
  circle_motion_info->radius = radius;
  circle_motion_info->lap_num = lap_num;
  circle_motion_info->direction = direction;

  // send Command to Machine
  int request_id = generate_request_id();
  send_machine_command(request_id, circle_motion_info);
  return request_id;
}

int MotionManager::request_line_motion(VELOCITY_LEVEL velocity, double distance)
{
  std::cout << "MotionManager request_line_motion" << std::endl;
  // check navigation
  if (status_monitor_->get_navigation_status()) {
    std::cout << "navigation is running, request motion failed" << std::endl;
    return 0;
  }

  // check motion_status
  if (!machine_on_idle_) {
    std::cout << "machine state is not idle, request motion failed" << std::endl;
    return 0;
  }

  // check motion parameters
  if (distance <= 0) {
    std::cerr << "line motion parameter error" << std::endl;
    return 0;
  }

  auto line_motion_info = std::make_shared<LineMotionInfo>();
  line_motion_info->motion_type = MOTION_TYPE::LINE_MOTION;
  line_motion_info->velocity_level = velocity;
  line_motion_info->distance = distance;

  // send Command to Machine
  int request_id = generate_request_id();
  send_machine_command(request_id, line_motion_info);
  return request_id;
}

int MotionManager::request_rectangle_motion(VELOCITY_LEVEL velocity,
    double width,
    double height,
    bool direction)
{
  std::cout << "MotionManager request_rectangle_motion" << std::endl;
  // check navigation
  if (status_monitor_->get_navigation_status()) {
    std::cout << "navigation is running, request motion failed" << std::endl;
    return 0;
  }

  // check motion_status
  if (!machine_on_idle_) {
    std::cout << "machine state is not idle, request motion failed" << std::endl;
    return 0;
  }

  // check motion parameters
  if (width <= 0 || height <= 0) {
    std::cerr << "rectangle motion parameter error" << std::endl;
    return 0;
  }

  auto rectangel_motion_info = std::make_shared<RectangleMotionInfo>();
  rectangel_motion_info->motion_type = MOTION_TYPE::RECTANGLE_MOTION;
  rectangel_motion_info->velocity_level = velocity;
  rectangel_motion_info->width = width;
  rectangel_motion_info->height = height;
  rectangel_motion_info->direction = direction;

  // send Command to Machine
  int request_id = generate_request_id();
  send_machine_command(request_id, rectangel_motion_info);
  return request_id;
}

int MotionManager::request_rotation_motion(VELOCITY_LEVEL velocity, double angle)
{
  std::cout << "MotionManager  request_rotation_motion" << std::endl;

  // check navigation
  if (status_monitor_->get_navigation_status()) {
    std::cout << "navigation is running, request motion failed" << std::endl;
    return 0;
  }

  // check motion_status
  if (!machine_on_idle_) {
    std::cout << "machine state is not idle, request motion failed" << std::endl;
    return 0;
  }

  if (std::fabs(angle) > 2.0f * PI) {
    angle = std::fmod(angle, 2.0f * PI);
  }
  std::cout << "angle:" << angle << std::endl;

  auto rotation_motion_info = std::make_shared<RotationMotionInfo>();
  rotation_motion_info->motion_type = MOTION_TYPE::ROTATION_MOTION;
  rotation_motion_info->velocity_level = velocity;
  rotation_motion_info->angle = angle;

  // send Command to Machine
  int request_id = generate_request_id();
  send_machine_command(request_id, rotation_motion_info);
  return request_id;
}

bool MotionManager::request_stop_motion(int request_id)
{
  std::cout << "MotionManager  request_stop_motion" << std::endl;
  if (request_id != current_request_id) {
    std::cerr << "stop motion failed, request_id:" << request_id << ", on_motion request_id"
              << current_request_id << std::endl;
    return false;
  }

  machine_->process_motion_stop_command(request_id);
  return true;
}

void MotionManager::update_pose(motion_pose pose)
{
  planner_->update_pose(pose);
}

int MotionManager::generate_request_id()
{
  if (request_count_ == std::numeric_limits<int>::max()) {
    request_count_ = 0;
  }
  request_count_++;
  std::cout << "MotionManager  generate_request_id request_id:" << request_count_ << std::endl;
  return request_count_;
}

}  // namespace motion_manager
}  // namespace qrb