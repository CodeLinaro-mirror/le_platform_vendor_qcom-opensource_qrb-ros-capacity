// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_IMAGE_RESIZE__RESIZE_HPP_
#define QRB_ROS_IMAGE_RESIZE__RESIZE_HPP_

#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "qrb_resize_acceleration_lib/eva_utils_lib.hpp"
#include "qrb_ros_transport/type/image.hpp"

namespace qrb_ros::resize {

class ResizeNode : public rclcpp::Node {
public:
  explicit ResizeNode(const rclcpp::NodeOptions &);

protected:
  std::shared_ptr<rclcpp::Subscription<qrb_ros::transport::type::Image>>
      image_sub_;
  std::shared_ptr<rclcpp::Publisher<qrb_ros::transport::type::Image>>
      image_pub_;

  bool dump_;

  int interpolation_;
  bool use_scale_;
  double scale_height_;
  double scale_width_;
  int height_;
  int width_;

  qrb::resize_acceleration::evaUtils utils;

  void Handle_callback(const qrb_ros::transport::type::Image &image_msg);
};

} // namespace qrb_ros::resize

#endif // QRB_ROS_IMAGE_RESIZE__RESIZE_HPP_
