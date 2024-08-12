# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear
# This project is currently under active development
#!/bin/bash
unset ADB_ID
if [ "$#" -eq 0 ]; then
    echo "Please provide at least one argument for adb serialNumber."
    exit 1
fi

while getopts ":s:" opt; do
    case $opt in
        s)
            ADB_ID="$OPTARG"
            ;;
        :)
            echo "Option -$OPTARG requires an argument." >&2
            exit 1
            ;;
        *)
            echo "Invalid option: -$OPTARG" >&2
            exit 1
            ;;
    esac
done

echo "ADB_ID: $ADB_ID"

package_name=qrb_ros_system_monitor

adb -s $ADB_ID shell "export HOME=/opt && source /usr/bin/ros_setup.sh && source /opt/qcom/qirp-sdk/qirp-setup.sh && ros2 run $package_name qrb_ros_system_monitor" &
adb -s $ADB_ID shell "export HOME=/opt && source /usr/bin/ros_setup.sh && source /opt/qcom/qirp-sdk/qirp-setup.sh && ros2 topic echo /memory"
wait

echo "run $package_name failed"
echo "Please make sure QIRP and $package_name are installed on device."
