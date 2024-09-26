// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <cstdio>
#include "pose_compensation/pose_compensation_executor.hpp"
#include "pcl/io/pcd_io.h"
#include "opencv2/opencv.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
inline void PoseCompensationExecutor::publish_feedback_(
    PoseCompensationState state, std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  auto end = std::chrono::high_resolution_clock::now();
  this->feedback_.state = state;
  this->feedback_.elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  this->action_response_callback_->publish_feedback(this->feedback_);
}

inline void PoseCompensationExecutor::stop_action_(bool& done)
{
  done = true;
  this->state_machine_instance.handle_state_machine_action_event(
      qrb::arm_manager::ArmServiceStateMachineEvent::ACTION_STOP,
      ActionCallback{ this->uuid_, nullptr });
}

inline void PoseCompensationExecutor::handle_error_(
    PoseCompensationState state, std::chrono::time_point<std::chrono::high_resolution_clock> start,
    bool& done)
{
  this->publish_feedback_(state, start);
  this->action_response_callback_->publish_result(false);
  this->stop_action_(done);
}

bool PoseCompensationExecutor::load_pose_file_(uint8_t id,
                                               pcl::PointCloud<pcl::PointXYZ>& point_cloud,
                                               ManipulatorTcpPose& pose)
{
  bool result = false;
  if (id != 0) {
    std::vector<uint8_t> valid_ids;
    result = this->file_manager_->check_id_file(id, valid_ids);
    if (result && !valid_ids.empty()) {
      // load point cloud data
      auto file_path = this->file_manager_->get_file_path(this->point_cloud_file_suffix_, id);
      if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_path, point_cloud) >= 0) {
        // load arm pose data
        file_path = this->file_manager_->get_file_path(this->arm_pose_file_suffix_, id);
        cv::FileStorage file(file_path, cv::FileStorage::READ);
        if (file.isOpened()) {
          file["position_x"] >> pose.position_x;
          file["position_y"] >> pose.position_y;
          file["position_z"] >> pose.position_z;
          file["orientation_x"] >> pose.orientation_x;
          file["orientation_y"] >> pose.orientation_y;
          file["orientation_z"] >> pose.orientation_z;
          file["orientation_w"] >> pose.orientation_w;
          file.release();
        } else {
          LOG(ERROR) << "open arm pose file failed.";
          result = false;
        }
      } else {
        LOG(ERROR) << "open point cloud file failed.";
        result = false;
      }
    } else {
      LOG(WARNING) << "id: " << std::to_string(id) << "pose file is not saved ";
      result = false;
    }
  } else {
    LOG(ERROR) << "id: 0 is invalid.";
  }
  return result;
}

bool PoseCompensationExecutor::get_pose_error_(double& x_err, double& y_err, double& yaw,
                                               double& score)
{
  if (!this->source_point_cloud_.empty()) {
    this->source_point_cloud_.clear();
  }
  if (!this->point_cloud_subscriber_instance_.get_point_cloud(this->source_point_cloud_)) {
    LOG(ERROR) << "get point cloud failed.";
    return false;
  }
  Eigen::Matrix3d rotation;
  Eigen::Vector2d translation;
  if (!this->point_cloud_registration_.icp_estimation(
          this->source_point_cloud_, this->target_point_cloud_, rotation, translation, score)) {
    LOG(ERROR) << "icp estimation failed.";
    return false;
  }
  x_err = translation(0);
  y_err = translation(1);
  this->transform_helper_.rotation_matrix2euler_angle(SingleRotation::R_Z, rotation, yaw);

  return true;
}

inline bool PoseCompensationExecutor::check_position_reached_(const double& x_err)
{
  if (std::abs(x_err) < POSITION_REACHED_THRESHOLD) {
    return true;
  } else {
    return false;
  }
}
inline bool PoseCompensationExecutor::check_angle_reached_(const double& x_err, const double& y_err,
                                                           const double& yaw, const double& score)
{
  if (Eigen::Vector2d(x_err, y_err).norm() < POSITION_REACHED_THRESHOLD ||
      (score < REGISTRATION_SCORE_THRESHOLD &&
       std::abs(yaw / M_PI * 180) < ANGLE_REACHED_THRESHOLD)) {
    return true;
  } else {
    return false;
  }
}

bool PoseCompensationExecutor::has_obstacle_(const pcl::PointCloud<pcl::PointXYZ>& point_cloud)
{
  for (std::size_t i = 0; i < point_cloud.size(); ++i) {
    double norm =
        std::sqrt(point_cloud[i].x * point_cloud[i].x + point_cloud[i].y * point_cloud[i].y);
    if (norm < POSITION_REACHED_THRESHOLD) {
      return true;
    }
  }
  return false;
}

void PoseCompensationExecutor::get_source_arm_pose_(const ManipulatorTcpPose& tcp_pose,
                                                    Eigen::Matrix3d& R_e1b1,
                                                    Eigen::Vector3d& T_e1b1)
{
  this->transform_helper_.quaternion2rotation_matrix(
      R_e1b1, std::array<double, 4>{ tcp_pose.orientation_x, tcp_pose.orientation_y,
                                     tcp_pose.orientation_z, tcp_pose.orientation_w });
  T_e1b1 = { tcp_pose.position_x, tcp_pose.position_y, tcp_pose.position_z };
}

void PoseCompensationExecutor::get_target_arm_pose_(const double& x_err, const double& y_err,
                                                    const double& yaw, const double& theta,
                                                    const Eigen::Matrix3d& R_e1b1,
                                                    const Eigen::Vector3d& T_e1b1,
                                                    ManipulatorTcpPose& tcp_pose)
{
  Eigen::Vector2d t_l2l1 = { x_err, y_err };
  Eigen::Vector3d T_l2l1(t_l2l1(0), t_l2l1(1), 0);
  double yaw_l2l1 = yaw;
  Eigen::Matrix3d R_l2l1;
  R_l2l1 << cos(yaw_l2l1), -sin(yaw_l2l1), 0, sin(yaw_l2l1), cos(yaw_l2l1), 0, 0, 0, 1;  // l2 To l1

  Eigen::Matrix3d R_l2b;
  R_l2b << cos(theta), -sin(theta), 0, sin(theta), cos(theta), 0, 0, 0, 1;  // arm_base To LiDAR
  Eigen::Vector3d T_l2b(0, -0.25, -0.15);                                   // arm_base To LiDAR
  Eigen::Matrix3d R_b2l = R_l2b.transpose();
  Eigen::Vector3d T_b2l = -R_b2l * T_l2b;
  Eigen::Matrix3d R_l1l2 = R_l2l1.transpose();
  Eigen::Vector3d T_l1l2 = -R_l1l2 * T_l2l1;
  Eigen::Matrix3d R_e1b2 = R_l2b * R_l1l2 * R_b2l * R_e1b1;
  Eigen::Vector3d T_e1b2 =
      R_l2b * R_l1l2 * R_b2l * T_e1b1 + R_l2b * R_l1l2 * T_b2l + R_l2b * T_l1l2 + T_l2b;

  tcp_pose.position_x = T_e1b2(0);
  tcp_pose.position_y = T_e1b2(1);
  tcp_pose.position_z = T_e1b2(2);
  std::array<double, 4> quaternion;
  this->transform_helper_.rotation_matrix2quaternion(R_e1b2, quaternion);
  tcp_pose.orientation_x = quaternion[0];
  tcp_pose.orientation_y = quaternion[1];
  tcp_pose.orientation_z = quaternion[2];
  tcp_pose.orientation_w = quaternion[3];
}

void PoseCompensationExecutor::start_pose_compensation(bool& stop, bool& done)
{
  if (this->action_response_callback_ && this->action_response_callback_->publish_feedback &&
      this->action_response_callback_->publish_result) {
    // STARTING
    auto start = std::chrono::high_resolution_clock::now();
    this->publish_feedback_(PoseCompensationState::STARTING, start);
    if (!this->file_manager_) {
      LOG(ERROR) << "pointer of file manager is nullptr.";
      this->handle_error_(PoseCompensationState::ERROR, start, done);
      return;
    }
    // set manipulator control mode
    ManipulatorSetControlMode set_control_mode{ DEFAULT_MANIPULATOR_ID,
                                                (int32_t)ManipulatorControlMode::CONTROLLING,
                                                false };
    if (!this->manipulator_control_manager_instance_.set_control_mode(set_control_mode) ||
        !set_control_mode.result) {
      LOG(ERROR) << "set control mode to controlling failed.";
      this->handle_error_(PoseCompensationState::ERROR, start, done);
      return;
    }

    if (!this->target_point_cloud_.empty()) {
      this->target_point_cloud_.clear();
    }
    ManipulatorTcpPose tcp_pose;
    if (!this->load_pose_file_(this->pose_id_, this->target_point_cloud_, tcp_pose)) {
      LOG(ERROR) << "load pose file failed.";
      this->handle_error_(PoseCompensationState::ERROR, start, done);
      return;
    }

    double x_err;
    double y_err;
    double yaw;
    double score;
    // AMR_ANGLE_ADJUSTING
    this->publish_feedback_(PoseCompensationState::AMR_ANGLE_ADJUSTING, start);
    while (!stop) {
      if (!this->get_pose_error_(x_err, y_err, yaw, score)) {
        this->handle_error_(PoseCompensationState::ERROR, start, done);
        return;
      }
      if (this->check_angle_reached_(x_err, y_err, yaw, score)) {
        break;
      } else {
        this->amr_motion_msg_ = { 0, 0, { yaw } };  // TODO: specify amr motion msg definition and
                                                    // the direction of yaw
        this->amr_motion_controller_instance_.control_amr_motion(this->amr_motion_msg_);
      }
    }
    if (stop) {
      this->stop_action_(done);
      return;
    }
    // AMR_POSITION_ADJUSTING
    this->publish_feedback_(PoseCompensationState::AMR_POSITION_ADJUSTING, start);
    while (!stop) {
      if (this->check_position_reached_(x_err) || this->has_obstacle_(this->source_point_cloud_)) {
        break;
      } else {
        this->amr_motion_msg_ = { 1, 0, { x_err } };  // TODO: specify amr motion msg definition
        this->amr_motion_controller_instance_.control_amr_motion(this->amr_motion_msg_);
      }
      if (!this->get_pose_error_(x_err, y_err, yaw, score)) {
        this->handle_error_(PoseCompensationState::ERROR, start, done);
        return;
      }
    }
    if (stop) {
      this->stop_action_(done);
      return;
    }
    // ARM_POSE_ADJUSTING
    this->publish_feedback_(PoseCompensationState::ARM_POSE_ADJUSTING, start);
    Eigen::Matrix3d R_e1b1;
    Eigen::Vector3d T_e1b1;
    this->get_source_arm_pose_(tcp_pose, R_e1b1, T_e1b1);
    this->get_target_arm_pose_(x_err, y_err, yaw, this->theta_, R_e1b1, T_e1b1, tcp_pose);
    ManipulatorTargetReachable check_pose_reachable{ DEFAULT_MANIPULATOR_ID, tcp_pose, false };
    if (this->manipulator_control_manager_instance_.check_target_reachable(check_pose_reachable)) {
      if (check_pose_reachable.result) {
        ManipulatorMoveTcpPose move_tcp_pose{ DEFAULT_MANIPULATOR_ID,
                                              DEFAULT_MANIPULATOR_CONTROL_PARAMS, tcp_pose, false };
        if (!this->manipulator_control_manager_instance_.move_tcp_pose(move_tcp_pose) ||
            !move_tcp_pose.result) {
          LOG(ERROR) << "move tcp pose failed.";
          this->handle_error_(PoseCompensationState::ERROR, start, done);
          return;
        }
      } else {
        LOG(WARNING) << "target arm tcp pose is unreachable.";
        this->publish_feedback_(PoseCompensationState::UNREACHABLE, start);
      }
    } else {
      LOG(ERROR) << "check target arm tcp pose failed.";
      this->handle_error_(PoseCompensationState::ERROR, start, done);
      return;
    }
    // DONE
    this->publish_feedback_(PoseCompensationState::DONE, start);
  } else {
    LOG(ERROR) << "pointer of action response callback is nullptr.";
  }

  this->stop_action_(done);
  return;
}
}  // namespace arm_manager
}  // namespace qrb