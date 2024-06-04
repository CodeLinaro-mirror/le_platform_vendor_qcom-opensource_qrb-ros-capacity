# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import os

from ament_index_python.packages import get_package_share_directory

import launch
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    composable_nodes = [
        ComposableNode(
            package='qrb_ros_image_resize',
            plugin='qrb_ros::resize::ResizeNode',
            name='resize',
            #remappings=[('/handler', '/image_raw')],
            parameters=[{
                'use_scale': False,
                'height': 300,
                'width': 300,
            }])
    ]

    container = ComposableNodeContainer(
        name='container',
        namespace='container',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=composable_nodes,
        output='screen'
    )

    return (launch.LaunchDescription([container,]))