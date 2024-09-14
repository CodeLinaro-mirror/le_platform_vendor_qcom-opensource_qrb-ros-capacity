#Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
#SPDX-License-Identifier: BSD-3-Clause-Clear
import os
from  ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

    package_dir = os.path.dirname(__file__)
    config_dir = os.path.join(package_dir, '../config/sem_mapping_config.yaml')


    return LaunchDescription([

    #Node(
    #    package='tf2_ros',
    #    executable='static_transform_publisher',
    #    arguments = ['0', '0', '0.325', '0', '0', '1', '0', 'base_link', 'arm_base_link']
    #),
    #Node(
    #    package='tf2_ros',
    #    executable='static_transform_publisher',
    #    arguments = ['-0.3009', '-0.013227', '0.60071', '-0.030386', '0.75038', '-0.6599', '0.023297', 'arm_base_link', 'fixed_arm_camera_link']
    #),
    Node(
        package="semantic_mapping",
        executable="semantic_mapping",
        name="semantic_mapping",
        parameters=[{"config_path":config_dir}]
    )
    ])
