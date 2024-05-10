# Copyright (c) 2023-2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

from setuptools import setup

package_name = 'qti_amr_ros2_control_keyboard'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Peng Wang',
    maintainer_email='quic_penwang@quicinc.com',
    description='AMR ROS2 control keyboard test tools',
    license='BSD-3-Clause-Clear',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'base_control = qti_amr_ros2_control_keyboard.base_control_keyboard:main',
        ],
    },
)
