// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_planner/local_path_tracer.hpp"

namespace qrb
{
namespace motion_manager
{

LocalPathTracer::LocalPathTracer(velocity_callback_func_t velocity_cb,
    std::shared_ptr<PurePursuit> pure_pursuit,
    motion_pose pose,
    std::shared_ptr<ConfigManager> config_manager)
  : velocity_cb_(velocity_cb), pure_pursuit_(pure_pursuit), config_manager_(config_manager)
{
  std::cout << "LocalPathTracer  create" << std::endl;
  running_ = true;
  update_pose(pose);
  log_debug_ = config_manager_->get_planner_debug();
}

LocalPathTracer::~LocalPathTracer()
{
  std::cout << "LocalPathTracer  destroy" << std::endl;
}

void LocalPathTracer::stop_running()
{
  running_ = false;
}

// Trace the local path
bool LocalPathTracer::trace_local_path(std::vector<motion_pose> & path,
    bool end_path,
    VELOCITY_LEVEL velocity_level)
{
  std::cout << "LocalPathTracer  trace_local_path" << std::endl;
  pure_pursuit_->set_path(path, config_manager_->get_front_distance(velocity_level));

  int path_size = path.size();
  int index = 0;
  motion_velocity velocity;
  std::cout << "path_size:" << path_size << ", velocity.line_velocity" << velocity.line_velocity
            << std::endl;

  while (running_) {
    velocity.line_velocity = config_manager_->get_line_velocity(velocity_level);
    if (log_debug_) {
      std::cout << "index:" << index << std::endl;
    }
    // trace to end pose
    if (index == path_size - 1) {
      velocity.line_velocity = 0.0f;
      velocity.angle_velocity = 0.0f;
      if (velocity_cb_ != nullptr) {
        std::cout << "locat path end. velocity is 0" << std::endl;
        velocity_cb_(velocity);
      }
      return true;
    }

    // trace to end index_offset_range_
    if (end_path && (index + index_offset_range_) > path_size) {
      velocity.line_velocity = velocity.line_velocity / 2.0f;
      if (log_debug_) {
        std::cout << "locat path to last index_offset_range_,  velocity = "
                  << velocity.line_velocity << std::endl;
      }
    }

    if (velocity.line_velocity < config_manager_->get_line_velocity_min()) {
      velocity.line_velocity = config_manager_->get_line_velocity_min();
    }

    // calcuate the velocity, and get the current nearest index
    index = pure_pursuit_->calculate_velocity_from_path(get_pose(), velocity, index_offset_range_);
    if (log_debug_) {
      std::cout << "calculate vel, index:" << index << ", line_v:" << velocity.line_velocity
                << ", angle_v:" << velocity.angle_velocity << std::endl;
    }

    if (index == -1 || index == path_size - 1) {
      velocity.line_velocity = 0.0f;
      velocity.angle_velocity = 0.0f;
      if (velocity_cb_ != nullptr) {
        velocity_cb_(velocity);
      }

      if (index == -1) {
        std::cerr << "calcute velocity error" << std::endl;
        return false;
      } else {
        std::cerr << "locat path end" << std::endl;
        return true;
      }
    }

    // TODO -- check angle_velocity min velocity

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

void LocalPathTracer::update_pose(motion_pose pose)
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_pose_ = pose;
}

motion_pose LocalPathTracer::get_pose()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_pose_;
}

}  // namespace motion_manager
}  // namespace qrb