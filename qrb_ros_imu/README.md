# qrb_ros_imu

## Components

| Component                 | Topic/Service | Type                     |
| ------------------------- | ------------- | ------------------------ |
| qrb_ros_imu::ImuComponent | /imu          | qrb::ros::ImuTypeAdapter |

## Node and Topics

Node list:

```bash
> ros2 node list
/imu_node
```

Topic list:
```bash
> ros2 topic list
/imu
```

## Build and Run

### Env prepare

Connect Network:
```bash
killall wpa_supplicant
wpa_supplicant -iwlan0 -Dnl80211 -c /data/misc/wifi/wpa_supplicant.conf  &
wpa_cli -iwlan0

disable_network 0
add_network
set_network 1 ssid "<wifi-name>"
set_network 1 psk "<wifi-passwork>"
enable_network 1
q

iw dev
```

Install ROS:
```bash
locale # check for UTF-8

apt update && apt install locales
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

locale # verify settings
apt install software-properties-common
add-apt-repository universe

apt update && apt install curl -y
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null

apt update
apt install ros-humble-desktop -y
apt install ros-dev-tools -y
```

### Build on the host PC and Run

```bash
cd <qirp-workspace>
source setup.sh

cd sample-code/qirp_nodes/perception_nodes/qrb_ros_imu
export AMENT_PREFIX_PATH="${OECORE_TARGET_SYSROOT}/usr;${OECORE_NATIVE_SYSROOT}/usr"
export PYTHONPATH=${PYTHONPATH}:${OECORE_TARGET_SYSROOT}/usr/lib/python3.10/site-packages

# for LE
export Python3_NumPy_INCLUDE_DIR=${OECORE_TARGET_SYSROOT}/usr/lib/python3.10/site-packages/numpy/core/include
# for LU
export Python3_NumPy_INCLUDE_DIR=${OECORE_TARGET_SYSROOT}/usr/lib/python3/dist-packages/numpy/core/include

colcon build --merge-install --cmake-args \
  -DPython3_ROOT_DIR=${OECORE_TARGET_SYSROOT}/usr \
  -DPython3_NumPy_INCLUDE_DIR=${Python3_NumPy_INCLUDE_DIR} \
  -DPYTHON_SOABI=cpython-310-aarch64-linux-gnu \
  -DCMAKE_STAGING_PREFIX=$(pwd)/install \
  -DCMAKE_PREFIX_PATH=$(pwd)/install/share \
  -DBUILD_TESTING=OFF
```

Push imu to device:
Please make sure QIRP is installed on device before you push the IMU ROS node to device.
```bash
cd sample-code/qirp_nodes/perception_nodes/qrb_ros_imu/install/qrb_ros_imu
tar czvf qrb_ros_imu.tar.gz include lib share
adb push qrb_ros_imu.tar.gz /opt/
adb shell "tar -zxf /opt/qrb_ros_imu.tar.gz -C /opt/qcom/qirp-sdk/usr/"
```

Run imu on device:
```bash
export HOME=/opt
source /opt/ros/humble/setup.sh && source /opt/qcom/qirp-sdk/share/qirp-setup.sh
ros2 run qrb_ros_imu imu_node
```

### Build on the device and Run

Push the imu on device:
```bash
cd sample-code/qirp_nodes/perception_nodes
adb push qrb_ros_imu /opt
```

Build the imu on device:
```bash
cd /opt/qrb_ros_imu
source /opt/ros/humble/setup.sh
colcon build --cmake-args -DBUILD_TESTING=FALSE
```

Run:
```bash
export HOME=/opt
source /opt/ros/humble/setup.sh && source /opt/qrb_ros_imu/install/local_setup.sh
ros2 run qrb_ros_imu imu_node
```

## Interfaces

### qrb::ros::ImuTypeAdapter

```
Header header
sensors_event_t sensor_ptr[2]
```

## Screenshot

```bash
> ros2 run qrb_ros_imu imu_node
sensor client recv from msg. User set sample_rate: 200 adjusted sample_rate: 200 len: 8
[INFO] [1651173089.082321950] [imu_node]: imu client connect success
[INFO] [1651173089.089598461] [imu_node]: imu component running...
```

```bash
> ros2 topic echo /imu
header:
  stamp:
    sec: 1651173123
    nanosec: 217505427
  frame_id: imu
orientation:
  x: 0.0
  y: 0.0
  z: 0.0
  w: 1.0
orientation_covariance:
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
angular_velocity:
  x: 0.0043942127376794815
  y: -0.004261054564267397
  z: -0.005925529170781374
angular_velocity_covariance:
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
linear_acceleration:
  x: -0.12689268589019775
  y: 0.002394201699644327
  z: 9.708487510681152
linear_acceleration_covariance:
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
---
```

## Parameters

| Parameter | Type    | Default Value | Description                                |
| --------- | ------- | ------------- | ------------------------------------------ |
| debug     | boolean | false         | Show the latency from sensor driver to ROS |

Run imu with parameters:

```bash
ros2 run qrb_ros_imu imu_node --ros-args -p debug:=true
```
