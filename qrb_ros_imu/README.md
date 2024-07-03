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

Build imu in QIRP SDK:
```bash
cd <qirp-workspace>
source setup.sh

cd sample-code/Product_SDK_Samples/Applications/QRB-ROS/qrb_ros_imu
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
cd sample-code/Product_SDK_Samples/Applications/QRB-ROS/qrb_ros_imu/install/qrb_ros_imu
tar czvf qrb_ros_imu.tar.gz include lib share
adb push qrb_ros_imu.tar.gz /opt/
adb shell "tar -zxf /opt/qrb_ros_imu.tar.gz -C /opt/qcom/qirp-sdk/usr/"
```

Run imu on device:
```bash
export HOME=/opt
source /usr/bin/ros_setup.sh && source /etc/profile.d/qirp-setup.sh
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
