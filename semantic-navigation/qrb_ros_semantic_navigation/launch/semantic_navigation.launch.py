# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
   semantic_navigation_conf_file = PathJoinSubstitution(
          [FindPackageShare("semantic_navigation"), "config", "senav.yaml"]
   )
   semantic_navigation_node = Node(
          package='semantic_navigation',
          executable='semantic_navigation_service',
          arguments=['--ros-args', '--log-level', 'FATAL'],
          parameters=[
              {'config_path': semantic_navigation_conf_file},
              {'costmap_topic': "/global_costmap/costmap"}
              ]
   )

   return LaunchDescription([semantic_navigation_node])

