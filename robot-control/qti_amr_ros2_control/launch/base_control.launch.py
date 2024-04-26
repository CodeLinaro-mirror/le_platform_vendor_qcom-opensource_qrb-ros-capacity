# Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch.actions import LogInfo
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    AMR_ROBOT_MODEL = os.getenv('AMR_ROBOT_MODEL', 'amr_robot')
    log_current_model = LogInfo(msg=['Using AMR model: {}'.format(AMR_ROBOT_MODEL)])

    config = os.path.join(
        get_package_share_directory('qti_amr_ros2_control'),
        'config',
        AMR_ROBOT_MODEL + '.yaml'
    )
    model = os.path.join(
        get_package_share_directory('qti_amr_urdf_description'),
        'urdf',
        AMR_ROBOT_MODEL + '.urdf'
    )
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    robot_base_node = Node(
        package='qti_amr_ros2_control',
        executable='base_control',
        output='screen',
        parameters=[config]
    )
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    return LaunchDescription([
        robot_base_node,
        robot_state_publisher_node,
        log_current_model,
    ])
