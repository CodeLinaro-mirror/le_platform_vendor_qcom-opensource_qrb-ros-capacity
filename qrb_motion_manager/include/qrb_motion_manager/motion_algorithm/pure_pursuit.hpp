// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__PURE_PURSUIT_HPP_
#define QRB_MOTION_MANAGER__PURE_PURSUIT_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"

namespace qrb
{
namespace motion_manager
{

enum class CALCULATE_STATUS : int
{
  END_PATH = 0,
  ON_RUNNING,
  ERROR,
};

class PurePursuit
{
public:
  PurePursuit(bool debug);

  ~PurePursuit();

  void set_path(std::vector<motion_pose> & path, double front_distance);

  int calculate_velocity_from_path(motion_pose pose, motion_velocity & velocity, int scope);

private:
  int get_nearest_pose_index(int start_index, motion_pose pose, int scope);

  int get_front_pose_index(int start_index, motion_pose pose, int scope);

  CALCULATE_STATUS calculate_vel(motion_pose pose, int target_index, motion_velocity & velocity);

  double calculate_pose_distance(motion_pose pose1, motion_pose pose2);

  double calculate_pose_angle(motion_pose pose1, motion_pose pose2);

  std::vector<motion_pose> path_;
  int next_index_;
  double front_distance_;
  bool debug_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__PURE_PURSUIT_HPP_