// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__LOCAL_PATH_TRACER_HPP_
#define QRB_MOTION_MANAGER__LOCAL_PATH_TRACER_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/common/config_manager.hpp"
#include "qrb_motion_manager/motion_algorithm/pure_pursuit.hpp"

namespace qrb
{
namespace motion_manager
{

class LocalPathTracer
{
public:
  LocalPathTracer(velocity_callback_func_t velocity_cb,
                  std::shared_ptr<PurePursuit> pure_pursuit,
                  motion_pose pose,
                  std::shared_ptr<ConfigManager> config_manager);

  ~LocalPathTracer();

  bool trace_local_path(std::vector<motion_pose>& path, bool end_path,
                        VELOCITY_LEVEL velocity_level);

  void update_pose(motion_pose pose);

  void stop_running();

private:
  motion_pose get_pose();

  std::shared_ptr<PurePursuit> pure_pursuit_;
  std::shared_ptr<ConfigManager> config_manager_;
  velocity_callback_func_t velocity_cb_;
  motion_pose current_pose_;
  int index_offset_range_ = 100;
  bool running_;
  std::mutex mutex_;
  bool log_debug_ = true;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__LOCAL_PATH_TRACER_HPP_