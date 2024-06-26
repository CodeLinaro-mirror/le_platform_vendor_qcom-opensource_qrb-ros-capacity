// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_COLORSPACE_CONVERT__COLORSPACE_CONVERT_HPP_
#define QRB_ROS_COLORSPACE_CONVERT__COLORSPACE_CONVERT_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>
#include "qrb_colorspace_convert_lib/colorspace_convert.hpp"
#include "qrb_ros_transport/type/image.hpp"

namespace qrb_ros::colorspace_convert
{
class ColorspaceConvertNode : public rclcpp::Node
{
public:
  explicit ColorspaceConvertNode(const rclcpp::NodeOptions& options);

protected:
  std::shared_ptr<rclcpp::Subscription<qrb_ros::transport::type::Image>> handle_sub_;
  std::shared_ptr<rclcpp::Publisher<qrb_ros::transport::type::Image>> handle_pub_;
  std::string conversion_type_;
  rclcpp::TimerBase::SharedPtr fps_timer_;
  int frame_cnt_;
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::milliseconds total_latency_;

  void rgb8_to_nv12_callback(const qrb_ros::transport::type::Image& handler);
  void nv12_to_rgb8_callback(const qrb_ros::transport::type::Image& handler);
  bool convert_core(const qrb_ros::transport::type::Image& handler, const std::string& type);
  void calculate_fps_and_latency();
};
}   // namespace qrb_ros::colorspace_convert

#endif  // QRB_ROS_COLORSPACE_CONVERT__COLORSPACE_CONVERT_HPP_
