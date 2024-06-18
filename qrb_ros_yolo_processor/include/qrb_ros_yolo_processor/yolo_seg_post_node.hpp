// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _QRB_ROS_YOLO_PROCESSOR_SEGMENTATION_POSTPROCESS_NODE_HPP_
#define _QRB_ROS_YOLO_PROCESSOR_SEGMENTATION_POSTPROCESS_NODE_HPP_

#include "qrb_ros_tensor_list_msgs/msg/tensor.hpp"
#include "qrb_ros_tensor_list_msgs/msg/tensor_list.hpp"
#include "qrb_yolo_processor/yolo_seg_postprocess.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace qrb_ros::yolo_processor
{
class YoloSegPostProcessNode : public rclcpp::Node
{
public:
  YoloSegPostProcessNode(const rclcpp::NodeOptions & options);
  ~YoloSegPostProcessNode() = default;

private:
  std::unique_ptr<qrb::yolo_processor::YoloSegPostProcessor> processor_{ nullptr };
  rclcpp::Subscription<qrb_ros_tensor_list_msgs::msg::TensorList>::SharedPtr sub_{ nullptr };
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_{ nullptr };

  void msg_callback(const qrb_ros_tensor_list_msgs::msg::TensorList::SharedPtr msg);
};

}  // namespace qrb_ros::yolo_processor

#endif  //_QRB_ROS_YOLO_PROCESSOR_SEGMENTATION_POSTPROCESS_NODE_HPP_
