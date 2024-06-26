// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_IMAGE_RESIZE__UTILS_HPP_
#define QRB_ROS_IMAGE_RESIZE__UTILS_HPP_

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace qrb_ros::resize {

#define MAX_HEIGHT 2160
#define MAX_WIDTH 3840
#define MIN_DST 64
#define LIMIT_SCALE 0.125

rmw_qos_profile_t getTopicQosProfile(rclcpp::Node *node,
                                     const std::string &topic) {
  /**
   * Given a topic name, get the QoS profile with which it is being published.
￼  * Replaces history and depth settings with default sensor values since they
cannot be retrieved.
   * @param node pointer to the ROS node
   * @param topic name of the topic
   * @returns QoS profile of the publisher to the topic. If there are several
publishers, it returns
   *     returns the profile of the first one on the list. If no publishers
exist, it returns
   *     the sensor data profile.
   */
  std::string topic_resolved =
      node->get_node_base_interface()->resolve_topic_or_service_name(topic,
                                                                     false);
  auto topics_info = node->get_publishers_info_by_topic(topic_resolved);
  if (topics_info.size()) {
    auto profile = topics_info[0].qos_profile().get_rmw_qos_profile();
    profile.history = rmw_qos_profile_sensor_data.history;
    profile.depth = rmw_qos_profile_sensor_data.depth;
    return profile;
  } else {
    return rmw_qos_profile_sensor_data;
  }
}

} // namespace qrb_ros::resize

#endif // QRB_ROS_IMAGE_RESIZE__UTILS_HPP_
