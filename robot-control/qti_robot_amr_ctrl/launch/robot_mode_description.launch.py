#<!-- Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved. -->
#<!-- SPDX-License-Identifier: BSD-3-Clause-Clear -->

import os
from pathlib import Path
import launch_ros.actions
import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,LogInfo,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    mini_diff = GroupAction([
        launch_ros.actions.Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            arguments=[os.path.join(get_package_share_directory('qti_robot_urdf'),'urdf','mini_diff_amr.urdf')],),
        launch_ros.actions.Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='link_to_laser',
            arguments=['0', '0', '0.2','0', '0','0','base_link','laser'],),
        launch_ros.actions.Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='footprint_to_link',
            arguments=['0', '0', '0.2','0', '0','0','base_footprint','base_link'],),
    ])

    senior_diff = GroupAction([
        launch_ros.actions.Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            arguments=[os.path.join(get_package_share_directory('qti_robot_urdf'),'urdf','senior_diff_amr.urdf')],),
        launch_ros.actions.Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='link_to_laser',
            arguments=['0.23', '0', '0.2','3.1416', '0','0','base_link','laser'],),
        launch_ros.actions.Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='footprint_to_link',
            arguments=['0', '0', '0.2','0', '0','0','base_footprint','base_link'],),
    ])

    # Create the launch description and populate
    ld = LaunchDescription()
    ld.add_action(mini_diff)
    return ld
