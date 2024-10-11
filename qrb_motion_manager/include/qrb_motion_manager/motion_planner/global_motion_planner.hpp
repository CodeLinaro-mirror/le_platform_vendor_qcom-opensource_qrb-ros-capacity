// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__GLOBAL_MOTION_PLANNER_HPP_
#define QRB_MOTION_MANAGER__GLOBAL_MOTION_PLANNER_HPP_

#include <vector>
#include <map>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/common/config_manager.hpp"
#include "qrb_motion_manager/motion_algorithm/motion_splitter.hpp"
#include "qrb_motion_manager/motion_algorithm/path_planner.hpp"
#include "qrb_motion_manager/motion_algorithm/pure_pursuit.hpp"
#include "qrb_motion_manager/motion_planner/planner.hpp"
#include "qrb_motion_manager/motion_planner/local_path_tracer.hpp"
#include "qrb_motion_manager/motion_planner/rotation_tracer.hpp"

namespace qrb
{
namespace motion_manager
{

class GlobalMotionPlanner : public qrb::motion_manager::Planner
{
public:
  GlobalMotionPlanner(velocity_callback_func_t velocity_cb,
                      motion_end_callback_func_t motion_end,
                      path_callback_func_t path_cb,
                      motion_pose pose,
                      std::shared_ptr<ConfigManager> config_manager);

  ~GlobalMotionPlanner();

  void start_motion_planning(std::shared_ptr<MotionInfo> global_motion) override;

  void stop_motion_planning() override;

  void update_pose(motion_pose pose) override;


private:
  void run_global_motion();

  void convert_motion_to_path();

  void run_local_motions();

  std::shared_ptr<ConfigManager> config_manager_;
  std::shared_ptr<MotionSplitter> motion_splitter_;
  std::shared_ptr<PathPlanner> path_planner_;
  std::shared_ptr<PurePursuit> pure_pursuit_;
  std::shared_ptr<LocalPathTracer> path_tracer_;
  std::shared_ptr<RotationTracer> rotation_tracer_;

  std::shared_ptr<MotionInfo> global_motion_;
  std::vector<motion_pose> planning_path_;
  std::vector<motion_pose> tracing_path_;
  std::shared_ptr<std::thread> planner_thread_;

  std::map<int, std::shared_ptr<MotionInfo>> local_motions_;
  std::map<int, motion_pose> local_start_pose_;
  std::map<int, std::vector<motion_pose>> local_paths_;

  int end_index_ = 0;
  bool running;
  std::mutex mutex_;
  motion_pose current_pose_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__GLOBAL_MOTION_PLANNER_HPP_