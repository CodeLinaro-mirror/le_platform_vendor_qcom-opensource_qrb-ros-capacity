// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/motion_planner/global_motion_planner.hpp"

namespace qrb
{
namespace motion_manager
{

GlobalMotionPlanner::GlobalMotionPlanner(velocity_callback_func_t velocity_cb,
    motion_end_callback_func_t motion_end,
    path_callback_func_t path_cb,
    motion_pose pose,
    std::shared_ptr<ConfigManager> config_manager)
  : qrb::motion_manager::Planner(velocity_cb, motion_end, path_cb)
{
  std::cout << "GlobalMotionPlanner  create" << std::endl;

  current_pose_ = pose;
  config_manager_ = config_manager;
  bool debug = config_manager_->get_planner_debug();
  motion_splitter_ = std::shared_ptr<MotionSplitter>(new MotionSplitter());
  path_planner_ = std::shared_ptr<PathPlanner>(new PathPlanner(debug));
  pure_pursuit_ = std::shared_ptr<PurePursuit>(new PurePursuit(debug));
  rotation_tracer_ =
      std::shared_ptr<RotationTracer>(new RotationTracer(velocity_cb, pose, config_manager_));
  path_tracer_ = std::shared_ptr<LocalPathTracer>(
      new LocalPathTracer(velocity_cb, pure_pursuit_, pose, config_manager_));
}

GlobalMotionPlanner::~GlobalMotionPlanner()
{
  std::cout << "GlobalMotionPlanner  destroy" << std::endl;
}

void GlobalMotionPlanner::start_motion_planning(std::shared_ptr<MotionInfo> global_motion)
{
  std::cout << "GlobalMotionPlanner  start_motion_planning" << std::endl;
  global_motion_ = global_motion;

  running = true;
  planner_thread_ =
      std::make_shared<std::thread>(std::mem_fn(&GlobalMotionPlanner::run_global_motion), this);
}

void GlobalMotionPlanner::run_global_motion()
{
  std::cout << "GlobalMotionPlanner  run_global_motion" << std::endl;
  local_motions_.clear();
  local_start_pose_.clear();
  local_paths_.clear();

  // split motion
  motion_splitter_->split_motion(global_motion_, current_pose_, local_motions_, local_start_pose_);

  // convert to paths
  convert_motion_to_path();

  // publish planning path
  if (path_cb_ != nullptr) {
    path_cb_(planning_path_, PATH_TYPE::PLANNING_PATH);
  }

  // loop path
  run_local_motions();

  // publish tracing path
  if (path_cb_ != nullptr) {
    path_cb_(tracing_path_, PATH_TYPE::TRACING_PATH);
  }

  // end planner
  if (motion_end_ != nullptr && running) {
    motion_end_();
  }
}

void GlobalMotionPlanner::stop_motion_planning()
{
  std::cout << "GlobalMotionPlanner  stop_motion_planning" << std::endl;
  running = false;
  path_tracer_->stop_running();
  rotation_tracer_->stop_running();

  if (planner_thread_->joinable()) {
    planner_thread_->join();
  }
}

void GlobalMotionPlanner::convert_motion_to_path()
{
  std::cout << "GlobalMotionPlanner  convert_motion_to_path" << std::endl;

  std::map<int, std::shared_ptr<MotionInfo>>::iterator iter;
  for (iter = local_motions_.begin(); iter != local_motions_.end(); ++iter) {
    auto motion = iter->second;
    int index = iter->first;
    std::vector<motion_pose> path;

    switch (motion->motion_type) {
      case MOTION_TYPE::ARC_MOTION:
        path_planner_->convert_motion_to_path(
            motion, local_start_pose_[index], config_manager_->get_angle_unit(), path);
        local_paths_[index] = path;
        planning_path_.insert(planning_path_.end(), path.begin(), path.end());
        break;
      case MOTION_TYPE::CIRCLE_MOTION:
        path_planner_->convert_motion_to_path(
            motion, local_start_pose_[index], config_manager_->get_angle_unit(), path);
        local_paths_[index] = path;
        planning_path_.insert(planning_path_.end(), path.begin(), path.end());
        break;
      case MOTION_TYPE::LINE_MOTION:
        path_planner_->convert_motion_to_path(
            motion, local_start_pose_[index], config_manager_->get_line_unit(), path);
        local_paths_[index] = path;
        planning_path_.insert(planning_path_.end(), path.begin(), path.end());
        break;
      case MOTION_TYPE::ROTATION_MOTION:
        break;
      default:
        break;
    }
  }
}

void GlobalMotionPlanner::run_local_motions()
{
  std::cout << "GlobalMotionPlanner  run_local_motions" << std::endl;
  std::map<int, std::shared_ptr<MotionInfo>>::iterator iter;
  bool is_end_path = false;
  bool result = false;
  int index = 0;

  // loop local motions
  for (iter = local_motions_.begin(); iter != local_motions_.end(); ++iter) {
    if (!running) {
      motion_velocity velocity;
      velocity.line_velocity = 0.0f;
      velocity.angle_velocity = 0.0f;
      if (velocity_cb_ != nullptr) {
        velocity_cb_(velocity);
      }
      return;
    }

    index = iter->first;
    auto local_motion = iter->second;
    std::cout << "run local motion index:" << index << ", end_indx" << end_index_
              << ", type:" << StringUtil::motion_type_to_string(local_motion->motion_type)
              << std::endl;

    if (index == end_index_) {
      is_end_path = true;
    } else {
      is_end_path = false;
    }

    if (local_motion->motion_type == MOTION_TYPE::ARC_MOTION ||
        local_motion->motion_type == MOTION_TYPE::CIRCLE_MOTION ||
        local_motion->motion_type == MOTION_TYPE::LINE_MOTION) {
      result = path_tracer_->trace_local_path(
          local_paths_[index], is_end_path, local_motion->velocity_level);
      if (!result) {
        std::cout << "trace local path end by request stop" << std::endl;
        return;
      }
    } else if (local_motion->motion_type == MOTION_TYPE::ROTATION_MOTION) {
      std::shared_ptr<RotationMotionInfo> rotation_motion =
          std::dynamic_pointer_cast<RotationMotionInfo>(local_motion);
      result = rotation_tracer_->trace_rotation_motion(
          rotation_motion->angle, is_end_path, local_motion->velocity_level);
      if (!result) {
        std::cout << "trace rotation path end by request stop" << std::endl;
        return;
      }
    } else {
      std::cerr << "motion type error" << std::endl;
      return;
    }
  }
}

void GlobalMotionPlanner::update_pose(motion_pose pose)
{
  current_pose_ = pose;
  path_tracer_->update_pose(pose);
  rotation_tracer_->update_pose(pose);
}

}  // namespace motion_manager
}  // namespace qrb