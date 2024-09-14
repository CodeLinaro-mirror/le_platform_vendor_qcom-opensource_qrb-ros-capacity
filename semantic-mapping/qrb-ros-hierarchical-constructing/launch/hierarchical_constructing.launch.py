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
    config_dir = os.path.join(package_dir, '../config/hie_constructing.yaml')

    return LaunchDescription([
    Node(
        package="hierarchical_constructing",
        executable="hierarchical_constructing",
        name="hierarchical_constructing",
        parameters=[{"config_path":config_dir}]
    )
    ])
