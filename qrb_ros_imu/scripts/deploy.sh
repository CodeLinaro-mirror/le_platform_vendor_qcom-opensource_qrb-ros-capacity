# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

scriptdir_battey="$(dirname "${THIS_SCRIPT}")"
package_name=qrb_ros_imu

cd $scriptdir_battey/../install/$package_name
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

result=$(adb shell "tar -zxf /opt/$package_name.tar.gz -C /opt/qcom/qirp-sdk/usr/")
if [[ $? -ne 0 ]]; then
    echo "deploy $package_name failed"
    echo "Please make sure connect with device before execute this script."
elif [[ $result =~ "Error" ]]; then
    echo "deploy $package_name failed"
    echo "Please make sure QIRP is installed on device before execute this script."
else
    echo "deploy $package_name successfully"
fi
