# qrb_ros_battery

## Components


| Component                              | Topic/Service  | Type                           |
| -------------------------------------- | -------------- | ------------------------------ |
| qrb_ros_battery::BatteryStateComponent | /battery_stats | sensor_msgs::msg::BatteryState |

## Node and Topics

Node list:

```bash
> ros2 node list
/battery_node
```

Topic list:
```bash
> ros2 topic list
/battery_stats
```

## Build and Run

### Env prepare in device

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

### Build Battery ROS node in QIRP SDK

```bash
cd <qirp-workspace>
source setup.sh

cd sample-code/qirp_nodes/perception_nodes/qrb_ros_battery
export AMENT_PREFIX_PATH="${OECORE_TARGET_SYSROOT}/opt/qcom/qirf-sdk/usr;${OECORE_TARGET_SYSROOT}/usr"
export PYTHONPATH=${OECORE_TARGET_SYSROOT}/usr/lib/python3.10/site-packages
export Python3_NumPy_INCLUDE_DIR=${OECORE_TARGET_SYSROOT}/usr/lib/python3.10/site-packages/numpy/core/include

colcon build --continue-on-error --cmake-args \
  -DCMAKE_PREFIX_PATH=${AMENT_PREFIX_PATH}/share \
  -DCMAKE_TOOLCHAIN_FILE=${OE_CMAKE_TOOLCHAIN_FILE} \
  -DBUILD_TESTING=OFF \
  -DCMAKE_MAKE_PROGRAM=/usr/bin/make \
  -DPYTHON_EXECUTABLE=${OECORE_NATIVE_SYSROOT}/usr/bin/python3 \
  -DPython3_NumPy_INCLUDE_DIR=${Python3_NumPy_INCLUDE_DIR}

```

Push battery to device:
Please make sure QIRP is installed on device before you push the Battery ROS node to device.
```bash
cd sample-code/qirp_nodes/perception_nodes/qrb_ros_battery/install/qrb_ros_battery
tar czvf qrb_ros_battery.tar.gz include lib share
scp qrb_ros_battery.tar.gz root@[ip-addr]:/opt/
ssh root@[ip-addr]
(ssh) tar -zxf /opt/qrb_ros_battery.tar.gz -C /opt/qcom/qirp-sdk/usr/
```

Run battery on device:
```bash
(ssh) export HOME=/opt
(ssh) source /opt/ros/humble/setup.sh && source /opt/qcom/qirp-sdk/qirp-setup.sh
(ssh) ros2 run qrb_ros_battery qrb_ros_battery
```

### Build Battery ROS node in Ubuntu

Push battery to device:
Please make sure QIRP is installed on device before you push the Battery ROS node to device.
```bash
cd sample-code/qirp_nodes/perception_nodes
tar czvf qrb_ros_battery.tar.gz qrb_ros_battery
scp qrb_ros_battery.tar.gz root@[ip-addr]:/opt/
ssh root@[ip-addr]
(ssh) tar -zxf /opt/qrb_ros_battery.tar.gz -C /data
```

Run battery on device:
```bash
(ssh) export HOME=/opt
(ssh) source /opt/ros/humble/setup.sh && source /opt/qcom/qirp-sdk/qirp-setup.sh
(ssh) cd /data/qrb_ros_battery
(ssh) colcon build
```

## Interfaces

### sensor_msgs::msg::BatteryState

```
Header  header
float32 voltage          # Voltage in Volts (Mandatory)
float32 temperature      # Temperature in Degrees Celsius (If unmeasured NaN)
float32 current          # Negative when discharging (A)  (If unmeasured NaN)
float32 charge           # Current charge in Ah  (If unmeasured NaN)
float32 capacity         # Capacity in Ah (last full capacity)  (If unmeasured NaN)
float32 design_capacity  # Capacity in Ah (design capacity)  (If unmeasured NaN)
float32 percentage       # Charge percentage on 0 to 1 range  (If unmeasured NaN)
uint8   power_supply_status     # The charging status as reported. Values defined above
uint8   power_supply_health     # The battery health metric. Values defined above
uint8   power_supply_technology # The battery chemistry. Values defined above
bool    present          # True if the battery is present

float32[] cell_voltage   # An array of individual cell voltages for each cell in the pack
                         # If individual voltages unknown but number of cells known set each to NaN
float32[] cell_temperature  # An array of individual cell temperatures for each cell in the pack
                            # If individual temperatures unknown but number of cells known set each to NaN
string location          # The location into which the battery is inserted. (slot number or plug)
string serial_number     # The best approximation of the battery serial number
```
## Screenshot

Run battery ros node:

```bash
> ros2 run qrb_ros_battery battery_node
[INFO] [1651167944.607857059] [battery_node]: Started Battery Node
```

```bash
> ros2 topic echo /battery_stats
header:
stamp:
sec: 1651168173
nanosec: 469346616
frame_id: battery_stats
voltage: 4257531.0
temperature: 250.0
current: -202334.0
charge: 3378240.0
capacity: 100.0
design_capacity: -1.0
percentage: 100.0
power_supply_status: 2
power_supply_health: 1
power_supply_technology: 2
present: true
cell_voltage:
- 4257531.0
cell_temperature:
- 250.0
location: battery_stats
serial_number: battery_stats
---
```

