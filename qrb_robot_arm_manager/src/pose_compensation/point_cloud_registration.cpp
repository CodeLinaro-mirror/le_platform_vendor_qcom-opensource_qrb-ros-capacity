// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/*
 * Software License Agreement (BSD License)
 *
 *  Point Cloud Library (PCL) - www.pointclouds.org
 *  Copyright (c) 2010, Willow Garage, Inc.
 *  Copyright (c) 2012-, Open Perception, Inc.
 *
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder(s) nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * $Id$
 *
 */

#include "pose_compensation/point_cloud_registration.hpp"
#define TEST
#ifdef TEST
#include <thread>
#endif

namespace qrb
{
namespace arm_manager
{
bool PointCloudRegistration::icp_estimation(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                                            const pcl::PointCloud<pcl::PointXYZ>& target_cloud,
                                            Eigen::Matrix3d& rotation, Eigen::Vector2d& translation,
                                            double& fit_score, IcpParams& params)
{
  pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
  pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>::Ptr est(
      new pcl::registration::TransformationEstimation2D<pcl::PointXYZ, pcl::PointXYZ>);
  icp.setTransformationEstimation(est);
  icp.setMaxCorrespondenceDistance(params.max_correspondence_distance);
  icp.setMaximumIterations(params.max_iterations);
  icp.setTransformationEpsilon(params.transformation_epsilon);
  icp.setEuclideanFitnessEpsilon(params.euclidean_fitness_epsilon);
  icp.setRANSACIterations(params.ransac_iterations);
  icp.setInputSource(source_cloud.makeShared());
  icp.setInputTarget(target_cloud.makeShared());
  pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
  icp.align(aligned_cloud);
  Eigen::Matrix4d transformation = icp.getFinalTransformation().cast<double>();
  rotation = transformation.block(0, 0, 3, 3);
  translation = transformation.block(0, 3, 2, 1);
  fit_score = icp.getFitnessScore();
  return icp.hasConverged();
}

bool PointCloudRegistration::icp_estimation(const pcl::PointCloud<pcl::PointXYZ>& source_cloud,
                                            const pcl::PointCloud<pcl::PointXYZ>& target_cloud,
                                            Eigen::Matrix3d& rotation, Eigen::Vector2d& translation,
                                            double& fit_score)
{
#ifdef TEST
  auto sc = source_cloud;
  auto tc = target_cloud;
  sc = tc;
  static int cnt = 1;
  double angle = M_PI_4;
  if (cnt++ < 10) {
    rotation << std::cos(angle), -std::sin(angle), 0, std::sin(angle), std::cos(angle), 0, 0, 0, 1;
    translation(0) = 1;
    translation(1) = 1;
    fit_score = 0.1;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  } else {
    angle = 0;
    rotation << std::cos(angle), -std::sin(angle), 0, std::sin(angle), std::cos(angle), 0, 0, 0, 1;
    translation(0) = 0;
    translation(1) = 0;
  }
  return true;
#else
  return icp_estimation(source_cloud, target_cloud, rotation, translation, fit_score,
                        this->default_icp_params_);
#endif
}
}  // namespace arm_manager
}  // namespace qrb