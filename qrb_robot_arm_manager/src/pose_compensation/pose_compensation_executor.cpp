// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/pose_compensation_executor.hpp"

#include <cstdio>

#include "glog/logging.h"
#include "opencv2/opencv.hpp"
#include "pcl/io/pcd_io.h"

namespace qrb
{
namespace arm_manager
{
inline void PoseCompensationExecutor::publish_feedback_(PoseCompensationState state,
    std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  auto end = std::chrono::high_resolution_clock::now();
  this->feedback_.state = state;
  this->feedback_.elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  this->action_response_callback_->publish_feedback(this->feedback_);
}

inline void PoseCompensationExecutor::stop_action_()
{
  memset(&this->uuid_, 0, sizeof(this->uuid_));
  this->action_response_callback_ = nullptr;
  this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_ACTION_END, nullptr);
}

inline void PoseCompensationExecutor::handle_error_(PoseCompensationState state,
    std::chrono::time_point<std::chrono::high_resolution_clock> start)
{
  this->publish_feedback_(state, start);
  this->action_response_callback_->publish_result(false);
  this->stop_action_();
}

bool PoseCompensationExecutor::load_pose_file_(uint8_t id,
    pcl::PointCloud<pcl::PointXYZ> & point_cloud,
    ManipulatorTcpPose & pose)
{
  std::vector<uint8_t> valid_ids;
  if (!this->file_manager_->check_id_file(id, valid_ids) || valid_ids.empty()) {
    LOG(ERROR) << "id: " << std::to_string(id) << "pose file is not saved ";
    return false;
  }

  // load point cloud data
  auto file_path = this->file_manager_->get_file_path(this->point_cloud_file_suffix_, id);
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_path, point_cloud) < 0) {
    LOG(ERROR) << "open point cloud file failed.";
    return false;
  }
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
    return false;
  }

  return true;
}

bool PoseCompensationExecutor::get_pose_error_(pcl::PointCloud<pcl::PointXYZ> & target_point_cloud,
    double & x_err,
    double & y_err,
    double & yaw,
    double & score)
{
  Eigen::Matrix3d rotation;
  Eigen::Vector2d translation;

  int try_num = 1;
  while (try_num <= 3) {
    pcl::PointCloud<pcl::PointXYZ> source_point_cloud;
    if (!this->point_cloud_subscriber_instance_.get_point_cloud(source_point_cloud)) {
      LOG(ERROR) << "get point cloud failed.";
      return false;
    }

    if (!this->point_cloud_registration_.icp_estimation(
            source_point_cloud, target_point_cloud, rotation, translation, score)) {
      LOG(ERROR) << "icp estimation failed";
      return false;
    } else if (score < REGISTRATION_SCORE_THRESHOLD) {
      break;
    } else {
      LOG(INFO) << "try-" << try_num << ", icp estimation score is: " << score;
    }
    try_num++;
  }
  if (try_num >= 4) {
    LOG(ERROR) << "icp estimation failed, score: " << score
               << " is larger than the threshold: " << REGISTRATION_SCORE_THRESHOLD;
    return false;
  }
  x_err = translation(0);
  y_err = translation(1);
  this->transform_helper_.rotation_matrix2euler_angle(SingleRotation::R_Z, rotation, yaw);

  return true;
}

inline bool PoseCompensationExecutor::check_position_reached_(const double & x_err)
{
  if (std::abs(x_err) < POSITION_REACHED_THRESHOLD) {
    return true;
  } else {
    return false;
  }
}
inline bool PoseCompensationExecutor::check_angle_reached_(const double & yaw)
{
  if (std::abs(yaw / M_PI * 180) < ANGLE_REACHED_THRESHOLD) {
    return true;
  } else {
    return false;
  }
}

bool PoseCompensationExecutor::has_obstacle_(const pcl::PointCloud<pcl::PointXYZ> & point_cloud)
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

void PoseCompensationExecutor::get_source_arm_pose_(const ManipulatorTcpPose & tcp_pose,
    Eigen::Matrix3d & R_e1b1,
    Eigen::Vector3d & T_e1b1)
{
  this->transform_helper_.quaternion2rotation_matrix(
      R_e1b1, std::array<double, 4>{ tcp_pose.orientation_x, tcp_pose.orientation_y,
                  tcp_pose.orientation_z, tcp_pose.orientation_w });
  T_e1b1 = { tcp_pose.position_x, tcp_pose.position_y, tcp_pose.position_z };
}

void PoseCompensationExecutor::get_target_arm_pose_(const double & x_err,
    const double & y_err,
    const double & yaw,
    const double & theta,
    const Eigen::Matrix3d & R_e1b1,
    const Eigen::Vector3d & T_e1b1,
    ManipulatorTcpPose & tcp_pose)
{
  Eigen::Vector2d t_l2l1 = { x_err, y_err };
  Eigen::Vector3d T_l2l1(t_l2l1(0), t_l2l1(1), 0);
  double yaw_l2l1 = yaw;
  Eigen::Matrix3d R_l2l1;
  R_l2l1 << cos(yaw_l2l1), -sin(yaw_l2l1), 0, sin(yaw_l2l1), cos(yaw_l2l1), 0, 0, 0, 1;  // l2 To l1

  Eigen::Matrix3d R_l2b;
  R_l2b << cos(theta), -sin(theta), 0, sin(theta), cos(theta), 0, 0, 0,
      1;                                   // arm_base To LiDAR
  Eigen::Vector3d T_l2b(0, -0.25, -0.15);  // arm_base To LiDAR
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

void PoseCompensationExecutor::start_pose_compensation(
    std::shared_ptr<StartPoseCompensationArg> arg)
{
  this->uuid_ = arg->uuid;
  this->action_response_callback_ = arg->action_response_callback;
  this->stop_ = false;

  auto start = std::chrono::high_resolution_clock::now();
  if (arg->pose_id <= 0) {
    LOG(ERROR) << "invalid record id.";
    this->handle_error_(PoseCompensationState::ERROR, start);
    return;
  }

  pcl::PointCloud<pcl::PointXYZ> target_point_cloud;
  ManipulatorTcpPose tcp_pose;
  if (!this->load_pose_file_(arg->pose_id, target_point_cloud, tcp_pose)) {
    LOG(ERROR) << "load pose file failed.";
    this->handle_error_(PoseCompensationState::ERROR, start);
    return;
  }

  // STARTING
  LOG(INFO) << "pose compensation starting ...";
  this->publish_feedback_(PoseCompensationState::STARTING, start);

  // set manipulator control mode
  ManipulatorSetControlMode set_control_mode{ DEFAULT_MANIPULATOR_ID,
    (int32_t)ManipulatorControlMode::CONTROLLING, false };
  if (!this->manipulator_control_manager_instance_.set_control_mode(set_control_mode) ||
      !set_control_mode.result) {
    LOG(ERROR) << "set control mode to controlling failed.";
    this->handle_error_(PoseCompensationState::ERROR, start);
    return;
  }

  double x_err;
  double y_err;
  double yaw;
  double score;
  AmrMotionMsg amr_motion_msg;
  // AMR_ANGLE_ADJUSTING
  LOG(INFO) << "pose compensation angle adjusting ...";
  this->publish_feedback_(PoseCompensationState::AMR_ANGLE_ADJUSTING, start);
  int try_cnt = 0;
  while (!this->stop_) {
    if (!this->get_pose_error_(target_point_cloud, x_err, y_err, yaw, score)) {
      this->handle_error_(PoseCompensationState::ERROR, start);
      return;
    }
    LOG(INFO) << "x_err: " << x_err << ", y_err: " << y_err << ", yaw: " << yaw / M_PI * 180
              << ", score: " << score;
    if (this->check_angle_reached_(yaw)) {
      break;
    } else {
      if (try_cnt >= 5) {
        this->handle_error_(PoseCompensationState::ERROR, start);
        LOG(ERROR) << "adjust angle failed.";
        return;
      }
      amr_motion_msg = { MOTION_TYPE_ROTATION, MOTION_VELOCITY_FAST, -yaw };
      if (!this->amr_motion_controller_instance_.control_amr_motion(amr_motion_msg)) {
        LOG(ERROR) << "control amr rotation failed.";
        break;
      }
    }
    try_cnt++;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (this->stop_) {
    this->stop_action_();
    return;
  }

  // AMR_POSITION_ADJUSTING
  LOG(INFO) << "pose compensation position adjusting ...";
  this->publish_feedback_(PoseCompensationState::AMR_POSITION_ADJUSTING, start);
  try_cnt = 0;
  while (!this->stop_) {
    if (this->check_position_reached_(x_err) || try_cnt >= 5) {
      break;
    } else {
      if (x_err < 0) {
        amr_motion_msg = { MOTION_TYPE_ROTATION, MOTION_VELOCITY_FAST, M_PI };
        if (!this->amr_motion_controller_instance_.control_amr_motion(amr_motion_msg)) {
          LOG(ERROR) << "control amr rotation failed.";
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
      amr_motion_msg = { MOTION_TYPE_LINE, MOTION_VELOCITY_LOW, std::abs(x_err) };
      if (!this->amr_motion_controller_instance_.control_amr_motion(amr_motion_msg)) {
        LOG(ERROR) << "control amr line motion failed.";
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (x_err < 0) {
        amr_motion_msg = { MOTION_TYPE_ROTATION, MOTION_VELOCITY_FAST, M_PI };
        if (!this->amr_motion_controller_instance_.control_amr_motion(amr_motion_msg)) {
          LOG(ERROR) << "control amr rotation failed.";
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
    };
    if (!this->get_pose_error_(target_point_cloud, x_err, y_err, yaw, score)) {
      this->handle_error_(PoseCompensationState::ERROR, start);
      return;
    }
    LOG(INFO) << "x_err: " << x_err << ", y_err: " << y_err << ", yaw: " << yaw / M_PI * 180
              << ", score: " << score;
    try_cnt++;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (this->stop_) {
    this->stop_action_();
    return;
  }

  // ARM_POSE_ADJUSTING
  LOG(INFO) << "pose compensation arm pose adjusting ...";
  this->publish_feedback_(PoseCompensationState::ARM_POSE_ADJUSTING, start);
  Eigen::Matrix3d R_e1b1;
  Eigen::Vector3d T_e1b1;
  this->get_source_arm_pose_(tcp_pose, R_e1b1, T_e1b1);
  this->get_target_arm_pose_(x_err, y_err, yaw, this->theta_, R_e1b1, T_e1b1, tcp_pose);

  try_cnt = 0;
  while (try_cnt < 3) {
    ManipulatorTargetReachable check_pose_reachable{ DEFAULT_MANIPULATOR_ID, tcp_pose, false };
    if (!this->manipulator_control_manager_instance_.check_target_reachable(check_pose_reachable)) {
      LOG(ERROR) << "check target arm tcp pose failed.";
      this->handle_error_(PoseCompensationState::ERROR, start);
      return;
    }

    if (check_pose_reachable.result) {
      ManipulatorMoveTcpPose move_tcp_pose{ DEFAULT_MANIPULATOR_ID,
        DEFAULT_MANIPULATOR_CONTROL_PARAMS, tcp_pose, false };
      if (!this->manipulator_control_manager_instance_.move_tcp_pose(move_tcp_pose) ||
          !move_tcp_pose.result) {
        LOG(ERROR) << "move tcp pose failed.";
        this->handle_error_(PoseCompensationState::ERROR, start);
        return;
      }
      break;
    } else {
      if (fabs(tcp_pose.position_x) >= fabs(tcp_pose.position_y)) {
        if (tcp_pose.position_x > 0) {
          tcp_pose.position_x -= 0.01;
        } else {
          tcp_pose.position_x += 0.01;
        }
      } else {
        if (tcp_pose.position_y > 0) {
          tcp_pose.position_y -= 0.01;
        } else {
          tcp_pose.position_y += 0.01;
        }
      }
    }
    try_cnt++;
  }
  if (try_cnt >= 3) {
    // UNREACHABLE
    LOG(INFO) << "target arm tcp pose is unreachable.";
    this->publish_feedback_(PoseCompensationState::UNREACHABLE, start);
    this->action_response_callback_->publish_result(false);
  } else {
    // DONE
    LOG(INFO) << "pose compensation done ...";
    this->publish_feedback_(PoseCompensationState::DONE, start);
    this->action_response_callback_->publish_result(true);
  }

  this->stop_action_();
  return;
}

void PoseCompensationExecutor::stop_pose_compensation()
{
  this->stop_ = true;
}

ActionUuid PoseCompensationExecutor::get_action_uuid()
{
  return this->uuid_;
}

}  // namespace arm_manager
}  // namespace qrb