/*
**************************************************************************************************
* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
* SPDX-License-Identifier: BSD-3-Clause-Clear
**************************************************************************************************
*/

#ifndef QRB_ROS_VIDEO__VIDEO_NODE_HPP_
#define QRB_ROS_VIDEO__VIDEO_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>

namespace qrb_ros
{
namespace video
{
template <typename InputMessageT, typename OutputMessageT>
class VideoNode : public rclcpp::Node
{
public:
  VideoNode(const std::string & node_name, const rclcpp::NodeOptions & options)
    : Node(node_name, options)
    , pixel_format(declare_parameter<std::string>("pixel-format", "nv12"))
    , format(declare_parameter<std::string>("format", "h264"))
  {
    RCLCPP_INFO(get_logger(), "VideoNode has been started.");

    subscription = this->template create_subscription<InputMessageT>(
        "input", 10, [this](const InputMessageT & msg) { handle_message(msg); });

    publisher = this->create_publisher<OutputMessageT>("output", 10);
  }

protected:
  std::string pixel_format;
  std::string format;

  typename rclcpp::Subscription<InputMessageT>::SharedPtr subscription;
  typename rclcpp::Publisher<OutputMessageT>::SharedPtr publisher;

  virtual bool handle_message(const InputMessageT & msg) = 0;
};
}  // namespace video
}  // namespace qrb_ros
#endif  // QRB_ROS_VIDEO__VIDEO_NODE_HPP_
