// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/point_cloud_subscriber.hpp"

namespace qrb
{
namespace arm_manager
{
PointCloudSubscriber& PointCloudSubscriber::get_instance()
{
  static PointCloudSubscriber instance;
  return instance;
}

bool PointCloudSubscriber::register_point_cloud_subscriber_callback(
    const std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> callback)
{
  if (callback) {
    this->get_point_cloud_callback_ = callback;
    return true;
  }
  return false;
}

bool PointCloudSubscriber::get_point_cloud(pcl::PointCloud<pcl::PointXYZ>& data)
{
  if (this->get_point_cloud_callback_) {
    return this->get_point_cloud_callback_(data);
  }
  return false;
}
}  // namespace arm_manager
}  // namespace qrb