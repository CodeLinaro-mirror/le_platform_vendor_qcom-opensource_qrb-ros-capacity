# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    """Launch file to start qti ARM node standalone."""

    qti_arm_daemon_node = Node(
        package='qti_arm_daemon',
        executable='qti_arm_daemon',
        output='screen'
    )

    return LaunchDescription([qti_arm_daemon_node])
