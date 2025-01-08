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
    RCLCPP_INFO(get_logger(), "VideoNode %s has been started.", node_name.c_str());

    subscription = this->template create_subscription<InputMessageT>(
        "input", 10, [this](const InputMessageT & msg) { handle_message(msg); });

    publisher = this->create_publisher<OutputMessageT>("output", 10);

    // format: ROS_VIDEO_DEBUG=<node_name1>:<debug_level>,<node_name2>:<debug_level>
    debug_level = ERROR;
    char * level = getenv("ROS_VIDEO_DEBUG");
    if (level != nullptr) {
      char * token = strtok(level, ",");
      while (token != nullptr) {
        if (strncmp(node_name.c_str(), token, node_name.size()) == 0) {
          debug_level = strtoul(token + node_name.size() + 1, nullptr, 16);
        }
        token = strtok(nullptr, ",");
      }
    }
  }

protected:
  std::string pixel_format;
  std::string format;
  uint32_t debug_level;

  constexpr static uint32_t ERROR = 0x1;
  constexpr static uint32_t WARNING = 0x2;
  constexpr static uint32_t INFO = 0x4;

  typename rclcpp::Subscription<InputMessageT>::SharedPtr subscription;
  typename rclcpp::Publisher<OutputMessageT>::SharedPtr publisher;

  virtual bool handle_message(const InputMessageT & msg) = 0;
};
}  // namespace video
}  // namespace qrb_ros
#endif  // QRB_ROS_VIDEO__VIDEO_NODE_HPP_
