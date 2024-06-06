// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_COLORSPACE_CONVERT__COLORSPACE_CONVERT_HPP_
#define QRB_ROS_COLORSPACE_CONVERT__COLORSPACE_CONVERT_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "qrb_colorspace_convert_lib/colorspace_convert.hpp"
#include "qrb_ros_transport/type/image.hpp"

namespace qrb_ros::colorspace_convert
{
class ColorspaceConvertNode : public rclcpp::Node
{
public:
  explicit ColorspaceConvertNode(const rclcpp::NodeOptions& options);

protected:
  void rgb8_to_nv12_callback(const qti_ros_common::ImageHandler& handler);
  void nv12_to_rgb8_callback(const qti_ros_common::ImageHandler& handler);

  std::shared_ptr<rclcpp::Subscription<qti_ros_common::ImageHandler>> handle_sub_;
  std::shared_ptr<rclcpp::Publisher<qti_ros_common::ImageHandler>> handle_pub_;
  std::string conversion_type_;
};
}   // namespace qrb_ros::colorspace_convert

#endif  // QRB_ROS_COLORSPACE_CONVERT__COLORSPACE_CONVERT_HPP_
