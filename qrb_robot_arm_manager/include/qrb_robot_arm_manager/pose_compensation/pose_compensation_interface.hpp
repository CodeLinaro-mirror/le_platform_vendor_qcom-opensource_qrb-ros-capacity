// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_INTERFACE_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_INTERFACE_HPP_

#include <memory>
#include <chrono>
#include <functional>
#include <vector>
#include "pcl/registration/icp.h"
#include "qrb_robot_arm_manager/utils/common.hpp"

namespace qrb
{
namespace arm_manager
{
enum class PoseCompensationState : int
{
  STARTING = 1,
  AMR_ANGLE_ADJUSTING = 2,
  AMR_POSITION_ADJUSTING = 3,
  ARM_POSE_ADJUSTING = 4,
  DONE = 0,
  UNREACHABLE = -1,
  ERROR = -2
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

constexpr int MOTION_TYPE_LINE = 1;
constexpr int MOTION_TYPE_ROTATION = 2;
constexpr int MOTION_VELOCITY_LOW = 0;
constexpr int MOTION_VELOCITY_MEDIUM = 1;
constexpr int MOTION_VELOCITY_FAST = 2;
struct AmrMotionMsg
{
  int type;
  int velocity_level;
  double value;  // distance in line; angle in ratation
};

struct StartPoseCompensationArg
{
  ActionUuid uuid;
  uint8_t pose_id;
  std::shared_ptr<PoseCompensationActionCallback> action_response_callback;
};

class PoseCompensationBase
{
public:
  virtual bool save_pose_file(uint8_t pose_id) = 0;
  virtual bool delete_pose_file(uint8_t pose_id) = 0;
  virtual bool check_pose_file(uint8_t pose_id, std::vector<uint8_t>& valid_ids) = 0;
  virtual bool start_pose_compensation(std::shared_ptr<StartPoseCompensationArg> arg) = 0;
  virtual bool stop_pose_compensation(ActionUuid uuid) = 0;
  virtual void register_point_cloud_subscriber(
      std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> callback) = 0;
  virtual void
  register_amr_motion_controller(std::function<bool(const AmrMotionMsg&)> callback) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_INTERFACE_HPP_