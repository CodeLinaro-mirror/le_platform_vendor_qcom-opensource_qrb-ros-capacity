#=============================================================================
#
#Copyright (c) 2025 Qualcomm Innovation Center, Inc. All rights reserved.
#SPDX-License-Identifier: BSD-3-Clause-Clear
#
#=============================================================================

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    abs_llm_conf_file = PathJoinSubstitution(
        [FindPackageShare("llm_genie"), "pre-built/arm64-ubuntu-2204/conf", "htp-model-config-tinyllama.json"]
    )
    is_launch_ = LaunchConfiguration('is_launch_', default='true')
    abs_config_path_para_ = LaunchConfiguration('abs_config_path_para_', default=abs_llm_conf_file)
    abs_config_path_para_cmd = DeclareLaunchArgument('abs_config_path_para_', default_value=abs_llm_conf_file, description='absolute config file path.' )

    llm_genie_node = Node(
        package='llm_genie',
        executable='llm_genie',
        output = 'screen',
        parameters=[
            {'is_launch_': is_launch_,
             'abs_config_path_para_': abs_config_path_para_}
        ]
    )

    return LaunchDescription([abs_config_path_para_cmd,
                              llm_genie_node])
