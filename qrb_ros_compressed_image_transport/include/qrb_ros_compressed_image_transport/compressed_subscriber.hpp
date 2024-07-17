// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_COMPRSSED_IMAGE_TRANSPORT__COMPRESSED_SUBSCRIBER_HPP_
#define QRB_ROS_COMPRSSED_IMAGE_TRANSPORT__COMPRESSED_SUBSCRIBER_HPP_

#include <image_transport/simple_subscriber_plugin.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/subscription_options.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>

namespace qrb_ros::compressed_image_transport
{
class QrbRosCompressedSubscriber final
  : public image_transport::SimpleSubscriberPlugin<sensor_msgs::msg::CompressedImage>
{
public:
  QrbRosCompressedSubscriber() : logger_(rclcpp::get_logger("qrb_ros_compressed_subscriber")) {}
  virtual ~QrbRosCompressedSubscriber() = default;

  virtual std::string getTransportName() const { return "qrb_ros_compressed"; }
  rclcpp::Logger logger_;

protected:
  void internalCallback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & message,
      const Callback & user_cb) override;
};
}  // namespace qrb_ros::compressed_image_transport

#endif  // QRB_ROS_COMPRSSED_IMAGE_TRANSPORT__COMPRESSED_SUBSCRIBER_HPP_
