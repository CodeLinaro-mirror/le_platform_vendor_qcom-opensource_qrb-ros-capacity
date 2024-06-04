#<!-- Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved. -->
#<!-- SPDX-License-Identifier: BSD-3-Clause-Clear -->

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
import launch_ros.actions

def generate_launch_description():
    qti_robot = LaunchConfiguration('qti_robot', default='true')
    return LaunchDescription([
        DeclareLaunchArgument(
            'qti_robot',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),
#the default mode is qti_amr
        launch_ros.actions.Node(
            condition=IfCondition(qti_robot),
            package='qti_robot_amr_ctrl',
            executable='qti_amr_node',
            parameters=[{'robot_frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                'cmd_vel': 'cmd_vel',
                'product_number': 0,}],
            remappings=[('/cmd_vel', 'cmd_vel'),],
            output='screen'),

#the default mode is not qti_amr
        launch_ros.actions.Node(
            condition=UnlessCondition(qti_robot),
            package='qti_robot_amr_ctrl',
            executable='qti_amr_node',
            parameters=[{'robot_frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                'cmd_vel': 'cmd_vel',
                'product_number': 0,}],
            output='screen')
  ])

