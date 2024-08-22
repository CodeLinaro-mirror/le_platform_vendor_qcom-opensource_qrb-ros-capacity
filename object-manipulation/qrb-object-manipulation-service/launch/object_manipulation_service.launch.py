# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("rml_63_gripper_description", package_name="rm_63_gripper_config").to_moveit_configs() 

    # MoveGroupInterface demo executable
    object_manipulation_service = Node(
        name="object_manipulation_service",
        package="object_manipulation_service",
        executable="object_manipulation_service",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
        ],
    )

    return LaunchDescription([object_manipulation_service])