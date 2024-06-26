// // Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// // SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_compressed_image_transport/compressed_subscriber.hpp"

#include <cv_bridge/cv_bridge.h>

#include <limits>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <rclcpp/exceptions/exceptions.hpp>
#include <rclcpp/parameter_client.hpp>
#include <vector>

namespace qrb_ros::compressed_image_transport
{
bool qrb_ros_jpeg_decode(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & message,
    sensor_msgs::msg::Image::SharedPtr & msg);

void QrbRosCompressedSubscriber::internalCallback(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr & message,
    const Callback & user_cb)
{
  sensor_msgs::msg::Image::SharedPtr msg;
  if (qrb_ros_jpeg_decode(message, msg)) {
    // Publish message to user callback
    user_cb(msg);
  } else {
    RCLCPP_ERROR(QrbRosCompressedSubscriber::logger_, "qrb compressed decode failed");
  }
}

// NV12 layout short description:
// NV12 has one luma "luminance" plane Y and one plane with U and V values interleaved.
// In NV12, chroma planes (blue and red) are subsampled in both
// the horizontal and vertical dimensions by a factor of 2.
// For a 2×2 group of pixels, you have 4 Y samples and 1 U and 1 V sample.
// It can be helpful to think of NV12 as I420 with the U and V planes interleaved.
// Here is a graphical representation of NV12. Each letter represents one bit
// For 1 NV12 pixel: YYYYYYYY UVUV
// For a 2-pixel NV12 frame: YYYYYYYYYYYYYYYY UVUVUVUV
void i420_to_nv12(unsigned char * i420_bytes, unsigned char * nv12_bytes, int width, int height)
{
  int y_len = width * height;
  int u_len = y_len / 4;
  // Y plane is no need to adjust, copy it directly
  memcpy(nv12_bytes, i420_bytes, width * height);
  // the U and V planes is interleaved
  for (int i = 0; i < u_len; i++) {
    nv12_bytes[y_len + 2 * i] = i420_bytes[y_len + i];              // U
    nv12_bytes[y_len + 2 * i + 1] = i420_bytes[y_len + u_len + i];  // V
  }
}

// I420 layout short description:
// It has the luma "luminance" plane Y first,
// then the U chroma plane and last the V chroma plane.
// The two chroma planes (blue and red projections) are sub-sampled
// in both the horizontal and vertical dimensions by a factor of 2
// For a single I420 pixel: YYYYYYYY UU VV
cv::Mat convert_to_nv12(const cv::Mat & img)
{
  cv::Mat yuv_img;
  // convert to YUV_I420 first
  cv::cvtColor(img, yuv_img, cv::COLOR_BGR2YUV_I420);

  int h = img.rows;
  int w = img.cols;

  cv::Mat nv12_img(h * 3 / 2, w, CV_8UC1);
  i420_to_nv12(yuv_img.data, nv12_img.data, h, w);

  return nv12_img;
}

bool qrb_ros_jpeg_decode(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & message,
    sensor_msgs::msg::Image::SharedPtr & msg)
{
  auto logger = rclcpp::get_logger("qrb_ros_compressed_subscriber");
  cv_bridge::CvImagePtr cv_ptr(new cv_bridge::CvImage);
  cv_ptr->header = message->header;

  if (message->format.find("nv12") == std::string::npos &&
      message->format.find("NV12") == std::string::npos) {
    RCLCPP_ERROR(
        logger, "qrb ros compressed only support nv12, format= %s ", message->format.c_str());
    return false;
  }

  if (message->format.find("jpeg compressed") == std::string::npos) {
    RCLCPP_ERROR(logger, "It is not a jpeg compressed image");
    return false;
  }

  cv_ptr->image = cv::imdecode(cv::Mat(message->data), cv::IMREAD_COLOR);
  int h = cv_ptr->image.rows;
  cv_ptr->image = convert_to_nv12(cv_ptr->image);
  msg = cv_ptr->toImageMsg();
  msg->height = h;
  msg->step = msg->step * 3 / 2;
  msg->encoding = "nv12";
  return true;
}

}  // namespace qrb_ros::compressed_image_transport
