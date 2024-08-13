// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/pose_file_saver.hpp"
#include "pcl/io/pcd_io.h"
#include "opencv2/opencv.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
bool PoseFileSaver::save_pose_file()
{
  bool result = false;
  if (this->file_manager_) {
    std::vector<uint8_t> valid_ids;
    result = this->file_manager_->check_id_file(this->pose_id_, valid_ids);
    if (result && valid_ids.empty()) {
      pcl::PointCloud<pcl::PointXYZ> point_cloud;
      result = this->point_cloud_subscriber_instance_.get_point_cloud(point_cloud);
      if (result) {
        auto file_path =
            this->file_manager_->get_file_path(this->point_cloud_file_suffix_, this->pose_id_);
        pcl::io::savePCDFile(file_path, point_cloud, true);

        ManipulatorGetTcpPose data;
        result = this->manipulator_control_manager_instance_.get_tcp_pose(data);
        if (result && data.result) {
          auto file_path =
              this->file_manager_->get_file_path(this->arm_pose_file_suffix_, this->pose_id_);
          cv::FileStorage file(file_path, cv::FileStorage::WRITE);
          if (file.isOpened()) {
            file << "position_x" << data.tcp_pose.position_x;
            file << "position_y" << data.tcp_pose.position_y;
            file << "position_z" << data.tcp_pose.position_z;
            file << "orientation_x" << data.tcp_pose.orientation_x;
            file << "orientation_y" << data.tcp_pose.orientation_y;
            file << "orientation_z" << data.tcp_pose.orientation_z;
            file << "orientation_w" << data.tcp_pose.orientation_w;
            file.release();
          } else {
            LOG(ERROR) << "open file failed.";
            result = false;
          }
          result = this->file_manager_->save_id_file(this->pose_id_);
        } else {
          LOG(ERROR) << "get arm pose failed.";
        }
      } else {
        LOG(ERROR) << "get point cloud failed.";
      }
    } else {
      LOG(ERROR) << "check id file failed or id file has been saved.";
    }
  } else {
    LOG(ERROR) << "pointer of file manager is nullptr.";
  }

  return result;
}
}  // namespace arm_manager
}  // namespace qrb