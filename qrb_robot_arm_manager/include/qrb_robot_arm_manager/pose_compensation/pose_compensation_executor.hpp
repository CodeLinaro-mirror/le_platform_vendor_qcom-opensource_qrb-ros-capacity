// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_EXECUTOR_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_EXECUTOR_HPP_

#include "qrb_robot_arm_manager/pose_compensation/pose_compensation_interface.hpp"
#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "pose_compensation/point_cloud_subscriber.hpp"
#include "pose_compensation/amr_motion_controller.hpp"
#include "pose_compensation/point_cloud_registration.hpp"
#include "utils/file_manager.hpp"
#include "pose_compensation/transform_helper.hpp"

namespace qrb
{
namespace arm_manager
{
constexpr double POSITION_REACHED_THRESHOLD = 0.1;
constexpr double ANGLE_REACHED_THRESHOLD = 5.0;
constexpr double REGISTRATION_SCORE_THRESHOLD = 0.07;

class PoseCompensationExecutor
{
public:
  PoseCompensationExecutor(std::shared_ptr<FileManager> file_manager,
                           const std::string& point_cloud_file_suffix,
                           const std::string& arm_pose_file_suffix)
    : file_manager_(file_manager)
    , point_cloud_file_suffix_(point_cloud_file_suffix)
    , arm_pose_file_suffix_(arm_pose_file_suffix)
  {
  }
  void start_pose_compensation(std::shared_ptr<StartPoseCompensationArg> arg);
  void stop_pose_compensation();
  ActionUuid get_action_uuid();

private:
  StateMachineManager& state_machine_instance_{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };
  PointCloudSubscriber& point_cloud_subscriber_instance_{ PointCloudSubscriber::get_instance() };
  AmrMotionController& amr_motion_controller_instance_{ AmrMotionController::get_instance() };
  PointCloudRegistration point_cloud_registration_;
  TransformHelper transform_helper_;

  const double theta_ = M_PI / 2;
  bool stop_{ false };
  ActionUuid uuid_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  std::string point_cloud_file_suffix_;
  std::string arm_pose_file_suffix_;
  std::shared_ptr<PoseCompensationActionCallback> action_response_callback_{ nullptr };
  PoseCompensationFeedback feedback_;

  inline void publish_feedback_(PoseCompensationState state,
                                std::chrono::time_point<std::chrono::high_resolution_clock> start);
  inline void stop_action_();
  inline void handle_error_(PoseCompensationState state,
                            std::chrono::time_point<std::chrono::high_resolution_clock> start);
  bool load_pose_file_(uint8_t id, pcl::PointCloud<pcl::PointXYZ>& point_cloud,
                       ManipulatorTcpPose& pose);
  bool get_pose_error_(pcl::PointCloud<pcl::PointXYZ>& target_point_cloud, double& x_err,
                       double& y_err, double& yaw, double& score);
  inline bool check_position_reached_(const double& x_err);
  inline bool check_angle_reached_(const double& yaw, const double& score);
  bool has_obstacle_(const pcl::PointCloud<pcl::PointXYZ>& point_cloud);
  void get_source_arm_pose_(const ManipulatorTcpPose& tcp_pose, Eigen::Matrix3d& R_e1b1,
                            Eigen::Vector3d& T_e1b1);
  void get_target_arm_pose_(const double& x_err, const double& y_err, const double& yaw,
                            const double& theta, const Eigen::Matrix3d& R_e1b1,
                            const Eigen::Vector3d& T_e1b1, ManipulatorTcpPose& tcp_pose);
};

}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_EXECUTOR_HPP_
