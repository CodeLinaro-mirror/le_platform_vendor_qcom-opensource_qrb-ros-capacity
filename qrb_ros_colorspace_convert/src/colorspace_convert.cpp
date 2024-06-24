// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_colorspace_convert/colorspace_convert.hpp"
#include <fstream>
#include <sys/mman.h>

using namespace qrb_ros::transport::image_utils;
constexpr char input_topic_name[] = "image_raw";
constexpr char output_topic_name[] = "image";

namespace qrb_ros::colorspace_convert
{
ColorspaceConvertNode::ColorspaceConvertNode(const rclcpp::NodeOptions& options)
: rclcpp::Node("colorspace_convert_node", options),
  frame_cnt_(0),
  start_time_(std::chrono::steady_clock::now()),
  total_latency_(0)
{
  // set parameter
  this->declare_parameter<std::string>("conversion_type", "nv12_to_rgb8");
  conversion_type_ = this->get_parameter("conversion_type").as_string();

  rclcpp::SubscriptionOptions sub_options;
  rclcpp::PublisherOptions pub_options;

  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

  // create subscriber()
  if (conversion_type_ == "rgb8_to_nv12") {
    RCLCPP_DEBUG(this->get_logger(), "colorspace convert type: rgb8_to_nv12");
    handle_sub_ = this->create_subscription<qrb_ros::transport::type::Image>(
        input_topic_name, 10,
        std::bind(&ColorspaceConvertNode::rgb8_to_nv12_callback, this,
                  std::placeholders::_1), sub_options);
  } else if (conversion_type_ == "nv12_to_rgb8") {
    RCLCPP_DEBUG(this->get_logger(), "colorspace convert type: nv12_to_rgb8");
    handle_sub_ = this->create_subscription<qrb_ros::transport::type::Image>(
        input_topic_name, 10,
        std::bind(&ColorspaceConvertNode::nv12_to_rgb8_callback, this,
                  std::placeholders::_1), sub_options);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Invalid conversion type: %s",
                 conversion_type_.c_str());
    throw std::runtime_error("Invalid conversion type!");
  }

  // create publisher()
  handle_pub_ = this->create_publisher<qrb_ros::transport::type::Image>(
      output_topic_name, 10, pub_options);

  // Set up a timer to calculate FPS every 5 seconds
  fps_timer_ = this->create_wall_timer(
      std::chrono::seconds(5),
      std::bind(&ColorspaceConvertNode::calculate_fps_and_latency, this));
}

bool ColorspaceConvertNode::convert_core(
    const qrb_ros::transport::type::Image &handler, const std::string &type)
{
  auto start_time = std::chrono::high_resolution_clock::now();
  std::string encoding = handler.encoding;

  uint32_t alignd_width = align_width(handler.width);
  uint32_t alignd_height = align_height(handler.height);

  RCLCPP_DEBUG(this->get_logger(), "input fd: %d", handler.dmabuf->fd());
  RCLCPP_DEBUG(this->get_logger(), "Received image with encoding: %s", encoding.c_str());
  RCLCPP_DEBUG(this->get_logger(), "input height: %d, width: %d", handler.height, handler.width);
  RCLCPP_DEBUG(this->get_logger(), "align height: %d, width: %d", alignd_height, alignd_width);

  if (encoding != "nv12" && encoding != "rgb8") {
    RCLCPP_ERROR(this->get_logger(), "Unsupported image encoding: %s", encoding.c_str());
    return false;
  }

  // core part
  bool success = false;
  qrb::colorspace_convert_lib::OpenGLESAccelerator accelerator;
  auto out_msg = std::make_unique<qrb_ros::transport::type::Image>();
  int img_size = 0;
  if (encoding == "nv12")
    img_size = get_image_align_size(alignd_width, alignd_height, "rgb8");
  else
    img_size = get_image_align_size(alignd_width, alignd_height, "nv12");

  auto dmabuf = lib_mem_dmabuf::DmaBuffer::alloc(img_size, "/dev/dma_heap/system");

  out_msg->dmabuf = dmabuf;
  out_msg->header = handler.header;
  out_msg->width = handler.width;
  out_msg->height = handler.height;
  auto input_fd = handler.dmabuf->fd();
  auto output_fd = out_msg->dmabuf->fd();

  if (type == "nv12_to_rgb8") {
    out_msg->encoding = "rgb8";
    success = accelerator.nv12_to_rgb8(input_fd, output_fd, alignd_width, alignd_height);
  } else if (type == "rgb8_to_nv12") {
    out_msg->encoding = "nv12";
    success = accelerator.rgb8_to_nv12(input_fd, output_fd, alignd_width, alignd_height);
  }

  if (!success) {
    RCLCPP_ERROR(this->get_logger(), "colorspace convert failed!");
    return false;
  }

  // calculate latency
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
  total_latency_ += duration;

  // publish image
  handle_pub_->publish(std::move(out_msg));
  frame_cnt_++;
  return true;
}

void ColorspaceConvertNode::nv12_to_rgb8_callback(const qrb_ros::transport::type::Image &handler)
{
  bool ret = convert_core(handler, "nv12_to_rgb8");
  if (!ret)
    RCLCPP_ERROR(this->get_logger(), "nv12_to_rgb8 convert fail!");
  else
    RCLCPP_DEBUG(this->get_logger(), "Convert done: nv12_to_rgb8");
}

void ColorspaceConvertNode::rgb8_to_nv12_callback(const qrb_ros::transport::type::Image &handler)
{
  bool ret = convert_core(handler, "rgb8_to_nv12");
  if (!ret)
    RCLCPP_ERROR(this->get_logger(), "rgb8_to_nv12 convert fail!");
  else
    RCLCPP_DEBUG(this->get_logger(), "Convert done: rgb8_to_nv12");
}

void ColorspaceConvertNode::calculate_fps_and_latency()
{
  auto current_time = std::chrono::steady_clock::now();
  std::chrono::duration<double> elapsed_seconds = current_time - start_time_;
  double fps = frame_cnt_ / elapsed_seconds.count();
  double average_latency = total_latency_.count() / static_cast<double>(frame_cnt_);

  RCLCPP_INFO(this->get_logger(), "Current FPS: %.2f", fps);
  RCLCPP_INFO(this->get_logger(), "Average Latency: %.2f milliseconds", average_latency);
  // Reset counters and start time
  frame_cnt_ = 0;
  total_latency_ = std::chrono::milliseconds(0);
  start_time_ = current_time;
}
} // namespace qrb_ros::colorspace_convert

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::colorspace_convert::ColorspaceConvertNode)