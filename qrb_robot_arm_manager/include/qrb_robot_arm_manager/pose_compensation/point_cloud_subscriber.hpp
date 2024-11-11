// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POINT_CLOUD_SUBSCRIBER_HPP_
#define QRB_ARM_MANAGER__POINT_CLOUD_SUBSCRIBER_HPP_

#include <functional>
#include "pcl/registration/icp.h"

namespace qrb
{
namespace arm_manager
{
class PointCloudSubscriber
{
private:
  PointCloudSubscriber() {}
  PointCloudSubscriber(const PointCloudSubscriber&) = delete;
  PointCloudSubscriber& operator=(const PointCloudSubscriber&) = delete;

  std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> get_point_cloud_callback_{ nullptr };

public:
  bool register_point_cloud_subscriber_callback(
      const std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> callback);
  bool get_point_cloud(pcl::PointCloud<pcl::PointXYZ>& data);

  static PointCloudSubscriber& get_instance();
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__POINT_CLOUD_SUBSCRIBER_HPP_