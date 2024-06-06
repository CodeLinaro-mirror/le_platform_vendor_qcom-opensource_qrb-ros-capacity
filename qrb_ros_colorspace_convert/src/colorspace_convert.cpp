// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_colorspace_convert/colorspace_convert.hpp"

namespace qrb_ros::colorspace_convert
{
ColorspaceConvertNode::ColorspaceConvertNode(const rclcpp::NodeOptions& options) : rclcpp::Node("colorspace_convert_node", options) 
{
  rclcpp::SubscriptionOptions sub_options;
  rclcpp::PublisherOptions pub_options;

  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

  this->declare_parameter<std::string>("conversion_type", "nv12_to_rgb8");
  conversion_type_ = this->get_parameter("conversion_type").as_string();

  if (conversion_type_ == "rgb8_to_nv12") {
    handle_sub_ = this->create_subscription<qti_ros_common::ImageHandler>(
      "/image_rbg8", 10, std::bind(&ColorspaceConvertNode::rgb8_to_nv12_callback, this, std::placeholders::_1), sub_options);

    handle_pub_ = this->create_publisher<qti_ros_common::ImageHandler>("/image_nv12", 10, pub_options);
  } else if (conversion_type_ == "nv12_to_rgb8") {
    handle_sub_ = this->create_subscription<qti_ros_common::ImageHandler>(
      "/image_nv12", 10, std::bind(&ColorspaceConvertNode::nv12_to_rgb8_callback, this, std::placeholders::_1), sub_options);

    handle_pub_ = this->create_publisher<qti_ros_common::ImageHandler>("/image_rbg8", 10, pub_options);
  } else {
      RCLCPP_ERROR(this->get_logger(), "Invalid conversion type: %s", conversion_type_.c_str());
  }
}

void ColorspaceConvertNode::nv12_to_rgb8_callback(const qti_ros_common::ImageHandler& handler)
{
  sensor_msgs::msg::Image msg;

  msg.height = handler.image().height;
  msg.width = handler.image().width;
  msg.header = handler.image().header;
  uint32_t dst_width = ALIGN(msg.width, ALIGN_WIDTH);
  uint32_t dst_height = ALIGN(msg.height, ALIGN_HEIGHT);

  RCLCPP_DEBUG(this->get_logger(), "handler height: %d, width: %d", handler.image().height,
               handler.image().width);

  RCLCPP_DEBUG(this->get_logger(), "align height: %d, width: %d", handler.align_height(),
               handler.align_width());

  RCLCPP_DEBUG(this->get_logger(), "dst height: %d, width: %d", dst_height, dst_width);

  int32_t output_fd = -1;
  qrb::colorspace_convert_lib::OpenGLESAccelerator accelerator;

  bool success = accelerator.nv12_to_rgb8(handler.fd(), output_fd, dst_width, dst_height);
  if (!success) {
    std::cerr << "nv12 to rgb8 failed" << std::endl;
  } else {
    std::cout << "nv12 to rgb8 success" << std::endl;
  }

  qti_ros_common::ImageHandler handler_msg;
  handler_msg.set_image(msg);
  handler_msg.set_fd(output_fd, dst_width, dst_height);
  handler_msg.register_fd_close_callback([this](int fd) {
    RCLCPP_INFO(this->get_logger(), "will destroy message, fd: %d", fd);
    close(fd);
  });

  handle_pub_->publish(std::move(handler_msg));
}

void ColorspaceConvertNode::rgb8_to_nv12_callback(const qti_ros_common::ImageHandler& handler)
{
  sensor_msgs::msg::Image msg;

  msg.height = handler.image().height;
  msg.width = handler.image().width;
  msg.header = handler.image().header;
  uint32_t dst_width = ALIGN(msg.width, ALIGN_WIDTH);
  uint32_t dst_height = ALIGN(msg.height, ALIGN_HEIGHT);

  RCLCPP_DEBUG(this->get_logger(), "handler height: %d, width: %d", handler.image().height,
               handler.image().width);

  RCLCPP_DEBUG(this->get_logger(), "align height: %d, width: %d", handler.align_height(),
               handler.align_width());

  RCLCPP_DEBUG(this->get_logger(), "dst height: %d, width: %d", dst_height, dst_width);

  int32_t output_fd = -1;
  qrb::colorspace_convert_lib::OpenGLESAccelerator accelerator;

  bool success = accelerator.rgb8_to_nv12(handler.fd(), output_fd, dst_width, dst_height);
  if (!success) {
    std::cerr << "nv12 to rgb8 failed" << std::endl;
  } else {
    std::cout << "nv12 to rgb8 success" << std::endl;
  }

  qti_ros_common::ImageHandler handler_msg;
  handler_msg.set_image(msg);
  handler_msg.set_fd(output_fd, dst_width, dst_height);
  handler_msg.register_fd_close_callback([this](int fd) {
    RCLCPP_INFO(this->get_logger(), "will destroy message, fd: %d", fd);
    close(fd);
  });

  handle_pub_->publish(std::move(handler_msg));
}
} // namespace qrb_ros::colorspace_convert

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::colorspace_convert::ColorspaceConvertNode)
