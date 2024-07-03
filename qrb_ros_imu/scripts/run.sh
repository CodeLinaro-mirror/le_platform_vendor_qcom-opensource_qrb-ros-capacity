# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

package_name=qrb_ros_imu

adb shell "export HOME=/opt && source /usr/bin/ros_setup.sh && source /etc/profile.d/qirp-setup.sh && ros2 run $package_name imu_node" &
adb shell "export HOME=/opt && source /usr/bin/ros_setup.sh && source /etc/profile.d/qirp-setup.sh && ros2 topic echo /imu"
wait

echo "run $package_name failed"
echo "Please make sure QIRP and $package_name are installed on device."
