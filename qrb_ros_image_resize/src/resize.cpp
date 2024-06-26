// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <fstream>
#include <string>

#include "cv_bridge/cv_bridge.h"

#include <qrb_ros_image_resize/resize.hpp>
#include <qrb_ros_image_resize/utils.hpp>

#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono> // - debug
#include <opencv2/opencv.hpp>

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
              " ===== Received an image message goto opencv resize.");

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
    RCLCPP_ERROR(this->get_logger(), "Unsupported image encoding: %s",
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
  cv::InterpolationFlags interpolation_flag =
      static_cast<cv::InterpolationFlags>(interpolation_ + 2);
  RCLCPP_INFO(this->get_logger(), "Interpolation flag set: %d",
              interpolation_flag);

  // read image from dmabuf
  auto src_size = qrb_ros::transport::image_utils::get_image_align_size(
      image_msg.width, image_msg.height, image_msg.encoding);
  auto data = std::make_unique<char[]>(src_size);
  qrb_ros::transport::image_utils::read_image_from_dmabuf(
      image_msg.dmabuf, data.get(), image_msg.width, image_msg.height,
      qrb_ros::transport::image_utils::get_image_stride(image_msg.width,
                                                        image_msg.encoding),
      image_msg.encoding, false);

  // Convert IMAGE nv12 to rgb
  cv_bridge::CvImagePtr cv_ptr(new cv_bridge::CvImage);
  cv::Mat y_plane(image_msg.height, image_msg.width, CV_8UC1, data.get());
  cv::Mat uv_plane(image_msg.height / 2, image_msg.width / 2, CV_8UC2,
                   data.get() + image_msg.width * image_msg.height);
  cv::cvtColorTwoPlane(y_plane, uv_plane, cv_ptr->image, cv::COLOR_YUV2RGB_NV12);

  // Save the resize before image
  std::string home_dir = std::getenv("HOME");
  RCLCPP_INFO(this->get_logger(), "home_dir is: %s", home_dir.c_str());
  if (dump_) {
    RCLCPP_INFO(this->get_logger(), "save src image jpg before resize");
    std::string save_before_path = home_dir + "/resize_before.jpg";
    cv::imwrite(save_before_path, cv_ptr->image);
    RCLCPP_INFO(this->get_logger(), "RGB image saved to %s",
                save_before_path.c_str());
  }

  // opencv resize image
  cv::Mat resized_image;
  auto time_opencv_start = std::chrono::high_resolution_clock::now();
  if (use_scale_) {
    RCLCPP_INFO(this->get_logger(), "Resizing image using scale factors.");
    cv::resize(cv_ptr->image, resized_image, cv::Size(), scale_width_,
               scale_height_, interpolation_flag);
  } else {
    RCLCPP_INFO(this->get_logger(),
                "Resizing image using width and height parameters.");
    cv::resize(cv_ptr->image, resized_image,
               cv::Size(out_msg->width, out_msg->height), 0, 0,
               interpolation_flag);
  }
  auto time_opencv_end = std::chrono::high_resolution_clock::now();
  RCLCPP_INFO(this->get_logger(), "Image resized.");

  // Save the resize after image
  if (dump_) {
    RCLCPP_INFO(this->get_logger(), "save dst image jpg after resize.");
    std::string save_after_path = home_dir + "/resize_after.jpg";
    cv::imwrite(save_after_path, resized_image);
    RCLCPP_INFO(this->get_logger(), "Resized RGB image saved to %s",
                save_after_path.c_str());
  }

  // Convert resized RGB to YUV I420 format
  RCLCPP_INFO(this->get_logger(), "Convert IMAGE rgb to nv12 start");
  cv::Mat yuv_image;
  cv::cvtColor(resized_image, yuv_image, cv::COLOR_BGR2YUV_I420);

  uint32_t uv_plane_height = out_msg->height / 2;
  uint32_t uv_plane_width = out_msg->width / 2;
  uint32_t nLenY = out_msg->height * out_msg->width;
  uint32_t nAlignLenY = dst_align_height * dst_align_width;
  uint32_t nLenU = nLenY / 4;
  // Split Y, U, and V planes
  cv::Mat y_plane_resized =
      yuv_image(cv::Rect(0, 0, out_msg->width, out_msg->height));
  cv::Mat u_plane_resized =
      yuv_image(cv::Rect(0, out_msg->height, uv_plane_width, uv_plane_height));
  cv::Mat v_plane_resized = yuv_image(cv::Rect(
      uv_plane_width, out_msg->height, uv_plane_width, uv_plane_height));
  std::vector<uchar> nv12_data(dst_align_width * dst_align_height * 3 / 2);
  // Copy Y plane
  for (uint32_t i = 0; i < dst_align_height; ++i) {
    memcpy(nv12_data.data() + i * dst_align_width,
           y_plane_resized.data + i * out_msg->width, out_msg->width);
  }
  // Copy UV plane
  for (uint32_t j = 0; j < uv_plane_height; j++) {
    for (uint32_t i = 0; i < uv_plane_width; i++) {
      nv12_data[nAlignLenY + j * dst_align_width + 2 * i] =
          u_plane_resized.data[j * uv_plane_width + i];
      nv12_data[nAlignLenY + j * dst_align_width + 2 * i + 1] =
          v_plane_resized.data[j * uv_plane_width + i];
    }
  }
  RCLCPP_INFO(this->get_logger(), "Convert IMAGE rgb to nv12 done");

  // Save NV12 yuv to file
  if (dump_) {
    RCLCPP_INFO(this->get_logger(), "save dst image yuv after resize");
    std::string path = home_dir + "/resize_after.yuv";
    std::ofstream outfile(path, std::ios::out | std::ios::binary);
    outfile.write(reinterpret_cast<const char *>(nv12_data.data()),
                  nv12_data.size());
    RCLCPP_INFO(this->get_logger(), 
                "Resized nv12 image saved to %s", path.c_str());
    outfile.close();
  }

  // publish image
  out_msg->height = out_msg->height;
  out_msg->width = out_msg->width;
  out_msg->header = image_msg.header;
  out_msg->encoding = image_msg.encoding;

  // Allocate dmabuf
  RCLCPP_INFO(this->get_logger(), "Allocate dmabuf size.");
  auto dst_size = qrb_ros::transport::image_utils::get_image_align_size(
      dst_align_width, dst_align_height, encoding);
  auto dmabuf =
      lib_mem_dmabuf::DmaBuffer::alloc(dst_size, "/dev/dma_heap/system");
  if (dmabuf == nullptr) {
    RCLCPP_ERROR(rclcpp::get_logger("image_test"), "dma buffer alloc failed");
  }
  auto step = qrb_ros::transport::image_utils::get_image_stride(dst_align_width,
                                                                encoding);
  if (!qrb_ros::transport::image_utils::save_image_to_dmabuf(
          dmabuf, nv12_data.data(), dst_align_width, dst_align_height, step,
          encoding)) {
    RCLCPP_ERROR(rclcpp::get_logger("image_test"), "dma buffer write failed");
  }
  out_msg->dmabuf = dmabuf;

  RCLCPP_INFO(this->get_logger(), "Publishing resized image.");
  image_pub_->publish(std::move(out_msg));
  RCLCPP_INFO(this->get_logger(), "Published resized image.");

  // chek time
  auto time_node_end = std::chrono::high_resolution_clock::now();
  auto time_opencv = std::chrono::duration_cast<std::chrono::microseconds>(
                         time_opencv_end - time_opencv_start)
                         .count();
  auto time_node = std::chrono::duration_cast<std::chrono::microseconds>(
                       time_node_end - time_node_start)
                       .count();
  RCLCPP_INFO(this->get_logger(), "run time opencv：%ld us", time_opencv);
  RCLCPP_INFO(this->get_logger(), "run time node：%ld us", time_node);
}

} // namespace qrb_ros::resize

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::resize::ResizeNode)