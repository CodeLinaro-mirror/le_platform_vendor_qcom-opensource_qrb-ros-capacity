// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_planner/rotation_tracer.hpp"

namespace qrb
{
namespace motion_manager
{

RotationTracer::RotationTracer(velocity_callback_func_t velocity_cb,
                               motion_pose pose,
                               std::shared_ptr<ConfigManager> config_manager)
  : velocity_cb_(velocity_cb), config_manager_(config_manager)
{
  std::cout << "RotationTracer  create" << std::endl;
  running_ = true;
  update_pose(pose);
  log_debug_ = config_manager_->get_planner_debug();
}

RotationTracer::~RotationTracer()
{
  std::cout << "RotationTracer  destroy" << std::endl;
}

void RotationTracer::stop_running()
{
  running_ = false;
}

bool RotationTracer::trace_rotation_motion(double target_angle,
                                           bool end_path,
                                           VELOCITY_LEVEL velocity_level)
{
  std::cout << "RotationTracer  trace_rotation_motion, target_angle:" << target_angle << std::endl;
  motion_pose start_pose = current_pose_;
  double rotation_angle = 0.0f;
  double target_scope = PI / 6.0f;

  motion_velocity velocity;
  velocity.line_velocity = 0.0f;

  while (running_)
  {
    velocity.angle_velocity = config_manager_->get_angle_velocity(velocity_level);
    bool dirction;
    if (target_angle > 0) {
      dirction = true;
    } else {
      dirction = false;
    }

    double current_pose = AngleUtil::convert_angle_to_2PI(current_pose_.angle);
    rotation_angle = AngleUtil::convert_angle_to_2PI(current_pose - start_pose.angle);
    if (!dirction) {
      rotation_angle = 2.0f * PI - rotation_angle;
    }

    if (log_debug_) {
      std::cout << "RotationTracer  trace_rotation_motion, rotation_angle:" << rotation_angle
                << ", target_angle:" << target_angle << std::endl;
    }
    // trace end
    if (std::fabs(std::fabs(target_angle) - rotation_angle) <= 0.01f) {
      velocity.line_velocity = 0.0f;
      velocity.angle_velocity = 0.0f;
      if (velocity_cb_ != nullptr) {
        velocity_cb_(velocity);
      }
      return true;
    }

    if (std::fabs(std::fabs(target_angle) - rotation_angle) <= target_scope) {
      velocity.angle_velocity = velocity.angle_velocity / 2.0f;
    }

    if (velocity.angle_velocity < config_manager_->get_angle_velocity_min()) {
      velocity.angle_velocity = config_manager_->get_angle_velocity_min();
    }

    if (!dirction) {
      velocity.angle_velocity = velocity.angle_velocity * -1.0f;
    }

    if (velocity_cb_ != nullptr) {
      velocity_cb_(velocity);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  velocity.line_velocity = 0.0f;
  velocity.angle_velocity = 0.0f;
  if (velocity_cb_ != nullptr) {
    velocity_cb_(velocity);
  }
  return false;
}

void RotationTracer::update_pose(motion_pose pose)
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_pose_ = pose;
}

motion_pose RotationTracer::get_pose()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_pose_;
}

}  // namespace motion_manager
}  // namespace qrb