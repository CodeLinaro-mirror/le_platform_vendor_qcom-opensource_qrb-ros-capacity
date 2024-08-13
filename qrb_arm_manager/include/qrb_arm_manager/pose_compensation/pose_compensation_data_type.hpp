// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_DATA_TYPE_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_DATA_TYPE_HPP_

#include <chrono>
#include <functional>
#include <vector>
#include "pcl/registration/icp.h"

namespace qrb
{
namespace arm_manager
{
enum class PoseCompensationState
{
  STARTING,
  AMR_ANGLE_ADJUSTING,
  AMR_POSITION_ADJUSTING,
  ARM_POSE_ADJUSTING,
  DONE,
  UNREACHABLE,
  ERROR
};
struct PoseCompensationFeedback
{
  PoseCompensationState state;
  std::chrono::milliseconds elapsed_time;
};
struct PoseCompensationActionCallback
{
  std::function<bool(PoseCompensationFeedback)> publish_feedback;
  std::function<bool(bool)> publish_result;
};
struct AmrMotionMsg
{
  int type;
  int velocity_level;
  std::vector<double> graphical_params;
};
struct PoseCompensationExecutorCallback
{
  std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> subscribe_point_cloud_msg;
  std::function<bool(const AmrMotionMsg& data)> send_amr_motion_msg;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_DATA_TYPE_HPP_