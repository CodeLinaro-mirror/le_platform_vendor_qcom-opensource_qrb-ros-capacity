// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__MOTION_SPLITTER_HPP_
#define QRB_MOTION_MANAGER__MOTION_SPLITTER_HPP_

#include <vector>
#include <map>

#include "qrb_motion_manager/common/common.hpp"

namespace qrb
{
namespace motion_manager
{

class MotionSplitter
{
public:
  MotionSplitter();

  ~MotionSplitter();

  void split_motion(std::shared_ptr<MotionInfo> global_motion,
                    motion_pose start_pose,
                    std::map<int, std::shared_ptr<MotionInfo>>& local_motions,
                    std::map<int, motion_pose>& local_start_pose);

private:
  void handle_motion_no_split(std::shared_ptr<MotionInfo> global_motion,
                              motion_pose start_pose,
                              std::map<int, std::shared_ptr<MotionInfo>>& local_motions,
                              std::map<int, motion_pose>& local_start_pose);

  void handle_rectangle_motion_split(std::shared_ptr<MotionInfo> global_motion,
                                     motion_pose start_pose,
                                     std::map<int, std::shared_ptr<MotionInfo>>& local_motions,
                                     std::map<int, motion_pose>& local_start_pose);

};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__MOTION_SPLITTER_HPP_