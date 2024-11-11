// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__PATH_PLANNER_HPP_
#define QRB_MOTION_MANAGER__PATH_PLANNER_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"

namespace qrb
{
namespace motion_manager
{

class PathPlanner
{
public:
  PathPlanner(bool debug);

  ~PathPlanner();

  void convert_motion_to_path(std::shared_ptr<MotionInfo> motion,
                              motion_pose& start_pose,
                              double unit,
                              std::vector<motion_pose>& path);

private:
  void convert_circle_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                     motion_pose& start_pose,
                                     double unit,
                                     std::vector<motion_pose>& path);

  void convert_arc_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                  motion_pose& start_pose,
                                  double unit,
                                  std::vector<motion_pose>& path);

  void convert_line_motion_to_path(std::shared_ptr<MotionInfo> motion,
                                   motion_pose& start_pose,
                                   double unit,
                                   std::vector<motion_pose>& path);

  bool debug_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__PATH_PLANNER_HPP_