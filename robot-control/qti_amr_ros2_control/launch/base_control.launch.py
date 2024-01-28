# Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import os
import launch
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    config = os.path.join(
        get_package_share_directory('qti_amr_ros2_control'),
        'config',
        'amr_default.yaml'
    )

    robot_base_node = Node(
        package='qti_amr_ros2_control',
        executable='base_control',
        namespace='qti_amr_ros2_control',
        name='base_control',
        output='screen',
        parameters=[config]
    )
    return launch.LaunchDescription([
        robot_base_node
    ])
