// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_compressed_image_transport/compressed_publisher.hpp"

#include <rclcpp/exceptions/exceptions.hpp>
#include <rclcpp/parameter_client.hpp>

#include "qrb_offline_jpeg_lib/offline_jpeg.hpp"

namespace qrb_ros::compressed_image_transport
{
bool qrb_ros_offline_jpeg_encode(const sensor_msgs::msg::Image & message,
    sensor_msgs::msg::CompressedImage & compressed);

void QrbRosCompressedPublisher::publish(const sensor_msgs::msg::Image & message,
    const PublishFn & publish_fn) const
{
  if (message.encoding != "nv12" && message.encoding != "NV12") {
    throw std::runtime_error(
        "unsupported encoding " + message.encoding + ", only support encoding nv12");
  }

  sensor_msgs::msg::CompressedImage compressed;
  if (qrb_ros_offline_jpeg_encode(message, compressed)) {
    publish_fn(compressed);
  } else {
    RCLCPP_ERROR(QrbRosCompressedPublisher::logger_, "qrb ros compressed encode failed");
  }
}

bool qrb_ros_offline_jpeg_encode(const sensor_msgs::msg::Image & message,
    sensor_msgs::msg::CompressedImage & compressed)
{
  auto logger = rclcpp::get_logger("qrb_ros_compressed_publisher");
  auto promise = std::make_shared<std::promise<void>>();
  auto callback = [&](std::shared_ptr<qrb::offline_jpeg_lib::DmaBuffer> buf, size_t encoded_size) {
    compressed.data.resize(encoded_size);
    if (!buf->sync_copy_to((void *)&(compressed.data[0]), encoded_size)) {
      RCLCPP_ERROR(logger, "copy compressed data error");
    }
    promise->set_value();
  };

  if (!qrb::offline_jpeg_lib::QrbJpegEncoder::get_instance().start_encoder(message.width,
          message.height, qrb::offline_jpeg_lib::InputFormat::nv12, (void *)&(message.data[0]),
          callback)) {
    RCLCPP_ERROR(logger, "start qrb ros encoder failed");
    return false;
  }
  promise->get_future().get();

  compressed.header = message.header;
  compressed.format = "nv12; jpeg compressed nv12";
  return true;
}

}  // namespace qrb_ros::compressed_image_transport
