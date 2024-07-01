// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "cv_bridge/cv_bridge.h"

#include <qrb_ros_image_resize/resize.hpp>
#include <qrb_ros_image_resize/utils.hpp>

#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono>     // - debug
#include <sys/mman.h> // - debug

namespace qrb_ros::resize {
ResizeNode::ResizeNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("ResizeNode", options) {
  auto qos_profile = getTopicQosProfile(this, "/image_raw");
  rclcpp::QoS converted_qos_profile =
      rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(qos_profile));

  rclcpp::SubscriptionOptions sub_options;
  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  image_sub_ = this->create_subscription<qrb_ros::transport::type::Image>(
      "/image_raw", converted_qos_profile,
      std::bind(&ResizeNode::Handle_callback, this, std::placeholders::_1),
      sub_options);

  rclcpp::PublisherOptions pub_options;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  image_pub_ = this->create_publisher<qrb_ros::transport::type::Image>(
      "/image_resize", 10, pub_options);

  dump_ = this->declare_parameter("dump_result", false);

  interpolation_ = this->declare_parameter("interpolation", 0);
  use_scale_ = this->declare_parameter("use_scale", false);
  scale_height_ = this->declare_parameter("scale_height", 1.0);
  scale_width_ = this->declare_parameter("scale_width", 1.0);
  height_ = this->declare_parameter("height", -1);
  width_ = this->declare_parameter("width", -1);
}

void ResizeNode::Handle_callback(
    const qrb_ros::transport::type::Image &image_msg) {
  RCLCPP_INFO(this->get_logger(),
              " ===== Received image message goto eva resize.");

  // Get current time
  auto time_node_start = std::chrono::high_resolution_clock::now();

  auto out_msg = std::make_unique<qrb_ros::transport::type::Image>();
  out_msg->height = use_scale_ ? image_msg.height * scale_height_ : height_;
  out_msg->width = use_scale_ ? image_msg.width * scale_width_ : width_;

  uint32_t align_width =
      qrb_ros::transport::image_utils::align_width(image_msg.width);
  uint32_t align_height =
      qrb_ros::transport::image_utils::align_height(image_msg.height);
  uint32_t dst_align_width =
      qrb_ros::transport::image_utils::align_width(out_msg->width);
  uint32_t dst_align_height =
      qrb_ros::transport::image_utils::align_height(out_msg->height);

  RCLCPP_INFO(this->get_logger(), "src width: %d, height: %d", image_msg.width,
              image_msg.height);
  RCLCPP_INFO(this->get_logger(), "src align width: %d, height: %d",
              align_width, align_height);
  RCLCPP_INFO(this->get_logger(), "dst width: %d, height: %d", out_msg->width,
              out_msg->height);
  RCLCPP_INFO(this->get_logger(), "dst align width: %d, height: %d",
              dst_align_width, dst_align_height);

  // Ensure the image src and dst size is valid
  if (image_msg.height > MAX_HEIGHT || image_msg.width > MAX_WIDTH ||
      image_msg.height <= 0 || image_msg.width <= 0) {
    RCLCPP_ERROR(this->get_logger(), "src image size is invalid");
    return;
  }
  if (use_scale_ &&
      (scale_height_ < LIMIT_SCALE || scale_width_ < LIMIT_SCALE ||
       scale_height_ > 1 || scale_width_ > 1)) {
    RCLCPP_ERROR(this->get_logger(), "dst image scale is invalid");
    return;
  }
  if (out_msg->height < MIN_DST || out_msg->width < MIN_DST ||
      out_msg->height > image_msg.height || out_msg->width > image_msg.width) {
    RCLCPP_ERROR(this->get_logger(), "dst image size is invalid");
    return;
  }

  // Get the image encoding and Ensure the image encoding is valid
  std::string encoding = image_msg.encoding;
  RCLCPP_INFO(this->get_logger(), "Received image with encoding: %s",
              encoding.c_str());
  if (encoding != "nv12") {
    RCLCPP_ERROR(this->get_logger(), "image encoding is invalid: %s",
                 encoding.c_str());
    return;
  }

  // Ensure the image interpolation is valid
  RCLCPP_INFO(this->get_logger(), "image interpolation is: %d", interpolation_);
  if (interpolation_ != 0 && interpolation_ != 1) {
    RCLCPP_ERROR(this->get_logger(), "image interpolation is invalid: %d",
                 interpolation_);
    return;
  }

  // Initialize eva
  if (!utils.initialized()) {
    RCLCPP_ERROR(this->get_logger(), "eva utils init failed");
    return;
  }

  // save yuv before resize - debug
  std::string home_dir = std::getenv("HOME");
  RCLCPP_INFO(this->get_logger(), "home_dir is: %s", home_dir.c_str());
  if (dump_) {
    RCLCPP_INFO(this->get_logger(), "save src image yuv before resize");
    RCLCPP_INFO(this->get_logger(), "image_msg align width: %d, height: %d",
                align_width, align_height);
    uint8_t *src =
        (uint8_t *)mmap(nullptr, align_width * align_height * 1.5, PROT_READ,
                        MAP_SHARED, image_msg.dmabuf->fd(), 0);
    if (src != MAP_FAILED) {
      std::string src_path = home_dir + "/resize_before.yuv";
      RCLCPP_INFO(this->get_logger(), "patch: %s", src_path.c_str());
      FILE *fp = fopen(src_path.c_str(), "wb");
      if (fp) {
        fwrite(src, align_width * 1.5, align_height, fp);
        if (fclose(fp) != 0) {
          RCLCPP_ERROR(this->get_logger(), "Failed to close file");
        }
      }
      munmap(src, align_width * align_height * 1.5);
    } else {
      RCLCPP_ERROR(this->get_logger(), "src mmap error");
    }
  } // save yuv before resize

  // eva resize image
  RCLCPP_INFO(this->get_logger(), "eva resize start");
  int32_t out_fd = -1;
  auto time_eva_start = std::chrono::high_resolution_clock::now();
  int status = utils.image_resize(image_msg.dmabuf->fd(), image_msg.width,
                                  image_msg.height, out_fd, out_msg->width,
                                  out_msg->height, encoding, interpolation_);
  auto time_eva_end = std::chrono::high_resolution_clock::now();
  if (status != 0) {
    RCLCPP_ERROR(
        this->get_logger(),
        "Image resize failed with status: %d, out put fd: %d, encoding: %s",
        status, out_fd, encoding.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "eva resize done");

  // save yuv after resize
  if (dump_) {
    RCLCPP_INFO(this->get_logger(), "save src image yuv after resize");
    RCLCPP_INFO(this->get_logger(), "dst align width: %d, height: %d",
                dst_align_width, dst_align_height);
    uint8_t *src =
        (uint8_t *)mmap(nullptr, dst_align_width * dst_align_height * 1.5,
                        PROT_READ, MAP_SHARED, out_fd, 0);
    if (src != MAP_FAILED) {
      std::string dst_path = home_dir + "/resize_after.yuv";
      RCLCPP_INFO(this->get_logger(), "patch: %s", dst_path.c_str());
      FILE *fp = fopen(dst_path.c_str(), "wb");
      if (fp) {
        fwrite(src, dst_align_width * 1.5, dst_align_height, fp);
        if (fclose(fp) != 0) {
          RCLCPP_ERROR(this->get_logger(), "Failed to close file");
        }
      }
      munmap(src, dst_align_width * dst_align_height * 1.5);
    } else {
      RCLCPP_ERROR(this->get_logger(), "dst mmap error");
    }
  } // save yuv after resize - debug

  // Transfor message
  out_msg->header = image_msg.header;
  out_msg->encoding = encoding;

  // alloc dmabuf
  auto size = qrb_ros::transport::image_utils::get_image_align_size(
      dst_align_width, dst_align_height, encoding);
  auto dmabuf = std::make_shared<lib_mem_dmabuf::DmaBuffer>(out_fd, size);
  if (!dmabuf) {
    RCLCPP_ERROR(this->get_logger(), "Failed to allocate dmabuf");
    return;
  }
  out_msg->dmabuf = dmabuf;

  // publish image
  RCLCPP_INFO(this->get_logger(), "Publishing resized image.");
  RCLCPP_INFO_STREAM(this->get_logger(),
                     "publish image fd: " << out_msg->dmabuf->fd());
  image_pub_->publish(std::move(out_msg));
  RCLCPP_INFO(this->get_logger(), "Published resized image.");

  auto time_node_end = std::chrono::high_resolution_clock::now();
  auto time_eva = std::chrono::duration_cast<std::chrono::microseconds>(
                      time_eva_end - time_eva_start)
                      .count();
  auto time_node = std::chrono::duration_cast<std::chrono::microseconds>(
                       time_node_end - time_node_start)
                       .count();
  RCLCPP_INFO(this->get_logger(), "run time eva：%ld us", time_eva);
  RCLCPP_INFO(this->get_logger(), "run time node：%ld us", time_node);
}

} // namespace qrb_ros::resize

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::resize::ResizeNode)