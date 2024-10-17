#Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
#SPDX-License-Identifier: BSD-3-Clause-Clear

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import launch_ros.actions

configurable_parameters = [
    {'name': 'semantic_map_path', 'default': '/root/super_market.json', 'description': "'semantic map path for loading'"},
    {'name': 'save_path', 'default': '/root/super_market_save.json', 'description': "'semantic map path for saving'"},
    {'name': 'add_object_threshold', 'default': '0.15', 'description': "'The position difference threshold to determine if the object to be added is a new one or existing one'"},
    {'name': 'delete_object_threshold', 'default': '0.05', 'description': "'The position difference threshold to determine if the object to be deleted is a new one or existing one'"}]

def declare_configurable_parameters(parameters):
    return [DeclareLaunchArgument(param['name'], default_value=param['default'], description=param['description']) for param in parameters]

def set_configurable_parameters(parameters):
    return dict([(param['name'], LaunchConfiguration(param['name'])) for param in parameters])

def generate_launch_description():
    map_server_node = launch_ros.actions.Node(
        package='map_service', executable='map_service',
        output='screen',
        parameters=[set_configurable_parameters(configurable_parameters)]
    )

    return LaunchDescription(declare_configurable_parameters(configurable_parameters) +
                             [map_server_node])
