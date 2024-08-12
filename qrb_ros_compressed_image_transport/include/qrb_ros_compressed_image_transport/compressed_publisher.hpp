// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_COMPRSSED_IMAGE_TRANSPORT__COMPRESSED_PUBLISHER_HPP_
#define QRB_ROS_COMPRSSED_IMAGE_TRANSPORT__COMPRESSED_PUBLISHER_HPP_

#include <image_transport/simple_publisher_plugin.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>

namespace qrb_ros::compressed_image_transport
{
class QrbRosCompressedPublisher
  : public image_transport::SimplePublisherPlugin<sensor_msgs::msg::CompressedImage>
{
public:
  QrbRosCompressedPublisher() : logger_(rclcpp::get_logger("qrb_ros_compressed_publisher")) {}
  virtual ~QrbRosCompressedPublisher() = default;

  virtual std::string getTransportName() const { return "qrb_ros_compressed"; }
  rclcpp::Logger logger_;

protected:
  void publish(const sensor_msgs::msg::Image & message, const PublishFn & publish_fn) const;
};
}  // namespace qrb_ros::compressed_image_transport

#endif  // QRB_ROS_COMPRSSED_IMAGE_TRANSPORT__COMPRESSED_PUBLISHER_HPP_
