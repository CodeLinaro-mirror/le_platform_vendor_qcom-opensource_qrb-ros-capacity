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

scriptdir_battey="$(dirname "${THIS_SCRIPT}")"
package_name=qrb_ros_system_monitor

cd $scriptdir_battey/../install
tar czvf $package_name.tar.gz include lib share
if [[ $? -ne 0 ]]; then
    echo "deploy $package_name failed"
    echo "Please run build.sh before execute this script."
    exit 1
fi

adb push $package_name.tar.gz /opt/
if [[ $? -ne 0 ]]; then
    echo "deploy $package_name failed"
    echo "Please make sure connect with device before execute this script."
    exit 1
fi

result=$(adb -s $ADB_ID shell "tar -zxf /opt/$package_name.tar.gz -C /opt/qcom/qirp-sdk/usr/")
if [[ $? -ne 0 ]]; then
    echo "deploy $package_name failed"
    echo "Please make sure connect with device before execute this script."
elif [[ $result =~ "Error" ]]; then
    echo "deploy $package_name failed"
    echo "Please make sure QIRP is installed on device before execute this script."
else
    echo "deploy $package_name successfully"
fi
