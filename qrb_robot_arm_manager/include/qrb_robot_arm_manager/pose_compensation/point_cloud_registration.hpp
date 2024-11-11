// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POINT_CLOUD_REGISTRATION_HPP_
#define QRB_ARM_MANAGER__POINT_CLOUD_REGISTRATION_HPP_

#include "pcl/registration/icp.h"
#include "pcl/registration/transformation_estimation_2D.h"

namespace qrb
{
namespace arm_manager
{
struct IcpParams
{
  double max_correspondence_distance;
  int max_iterations;
  double transformation_epsilon;
  double euclidean_fitness_epsilon;
  int ransac_iterations;
};

class PointCloudRegistration
{
public:
  bool icp_estimation(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                      const pcl::PointCloud<pcl::PointXYZ>& target_cloud, Eigen::Matrix3d& rotation,
                      Eigen::Vector2d& translation, double& fit_score, IcpParams& params);
  bool icp_estimation(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                      const pcl::PointCloud<pcl::PointXYZ>& target_cloud, Eigen::Matrix3d& rotation,
                      Eigen::Vector2d& translation, double& fit_score);

private:
  IcpParams default_icp_params_{ 30.0, 500, 1e-6, 1e-6, 0 };
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ROS__POSE_COMPENSATION__POINT_CLOUD_REGISTRATION_HPP_