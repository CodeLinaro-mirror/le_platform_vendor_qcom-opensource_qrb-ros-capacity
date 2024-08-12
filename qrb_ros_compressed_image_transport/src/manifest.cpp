// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <pluginlib/class_list_macros.hpp>

#include "qrb_ros_compressed_image_transport/compressed_publisher.hpp"
#include "qrb_ros_compressed_image_transport/compressed_subscriber.hpp"

PLUGINLIB_EXPORT_CLASS(qrb_ros::compressed_image_transport::QrbRosCompressedPublisher,
    image_transport::PublisherPlugin)

PLUGINLIB_EXPORT_CLASS(qrb_ros::compressed_image_transport::QrbRosCompressedSubscriber,
    image_transport::SubscriberPlugin)
