# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    # Voice Activation Node
    va_node = ComposableNode(
        package='qrb_ros_voice_activation',
        plugin='qrb_ros::voice_activation::VoiceActivationNode',
        name='voice_activation_node',
    )

    container = ComposableNodeContainer(
        name='va_node_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            va_node,
        ],
        output='screen'
    )

    return LaunchDescription([
        container
    ])
