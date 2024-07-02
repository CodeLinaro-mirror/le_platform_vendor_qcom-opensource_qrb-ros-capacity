# qrb_ros_system_monitor

## Components

| Component                                  | Topic/Service       | Type                                    |
| ------------------------------------------ | ------------------- | --------------------------------------- |
| qrb_ros_system_monitor::CpuMonitor         | /cpu                | qrb_ros_system_monitor::msg::CpuInfo    |
| qrb_ros_system_monitor::MemoryMonitor      | /memory             | qrb_ros_system_monitor::msg::MemoryInfo |
| qrb_ros_system_monitor::DiskMonitor        | /disk               | qrb_ros_system_monitor::msg::DiskInfo   |
| qrb_ros_system_monitor::SwapMonitor        | /swap               | qrb_ros_system_monitor::msg::SwapInfo   |
| qrb_ros_system_monitor::TemperatureMonitor | /temperature        | std_msgs::msg::Float32                  |
| qrb_ros_system_monitor::BatteryMonitor     | /battery            | std_msgs::msg::Float32                  |
| qrb_ros_system_monitor::SystemInfoServer   | /system_info_server | qrb_ros_system_monitor::msg::SystemInfo |

## Node and Topics

Node list:

```bash
> ros2 node list
/battery_monitor
/cpu_monitor
/disk_monitor
/memory_monitor
/swap_monitor
/system_info_server
/temperature_monitor
```

Topic list:
```bash
> ros2 topic list
/battery
/cpu
/disk
/memory
/swap
/temperature
```

## Build and Run

Build system monitor in QIRP SDK:
```bash
cd <qirp-workspace>
source setup.sh

cd sample-code/qirp_nodes/perception_nodes/qrb_ros_system_monitor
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

Push system monitor to device:
Please make sure QIRP is installed on device before you push the system monitor to device.
```bash
cd sample-code/qirp_nodes/perception_nodes/qrb_ros_system_monitor/install
tar czvf qrb_ros_system_monitor.tar.gz lib share
scp qrb_ros_system_monitor.tar.gz root@[ip-addr]:/opt/
ssh ssh root@[ip-addr]
(ssh) tar -zxf /opt/qrb_ros_system_monitor.tar.gz -C /opt/qcom/qirp-sdk/usr/
```

Run system monitor on device:
```bash
(ssh) export HOME=/opt
(ssh) setenforce 0
(ssh) source /usr/bin/ros_setup.sh && source /opt/qcom/qirp-sdk/qirp-setup.sh
(ssh) ros2 run qrb_ros_system_monitor qrb_ros_system_monitor
```

## Interfaces

### qrb_ros_system_monitor::msg::CpuInfo

```
float32 usage
uint64 user
uint64 nice
uint64 system
uint64 idle
uint64 iowait
uint64 irq
uint64 softirq
uint64 steal
uint64 guest
uint64 guest_nice
```

### qrb_ros_system_monitor::msg::MemoryInfo

```
# memory information
# provided by `cat /proc/meminfo`
# unit: kB
uint64 mem_total
uint64 mem_free
uint64 mem_available
uint64 buffers
uint64 cached
uint64 swap_total
uint64 swap_free
```

### qrb_ros_system_monitor::msg::DiskInfo

```
FileSystem[] fslist
```
FileSystem.msg
```
# provided by `df -BM`
string fs
string type
uint32 total    # MB
uint32 used     # MB
uint32 avail    # MB
uint32 use_rate
string mount
```

### qrb_ros_system_monitor::msg::SwapInfo

```
SwapItem[] swaplist
```

SwapItem.msg
```
string file_name
string type
uint64 size
uint64 used
uint32 priority
```

### qrb_ros_system_monitor::msg::SystemInfo

```
---
uint32 cpu_count
uint32 mem_total    # MB
uint32 swap_total   # MB
uint64 disk_total   # MB
```

## Screenshot

```bash
> ros2 run qrb_ros_system_monitor qrb_ros_system_monitor
[INFO] [1692151800.208361336] [cpu_monitor]: CPU Monitor start
[INFO] [1692151800.211344610] [memory_monitor]: Memory Monitor start
[INFO] [1692151800.216442738] [temperature_monitor]: Temperature Monitor start
[INFO] [1692151800.226123901] [disk_monitor]: DISK Monitor start
[INFO] [1692151800.232462630] [swap_monitor]: Swap Monitor start
[INFO] [1692151800.235953082] [battery_monitor]: Battery Monitor start
[INFO] [1692151800.239344317] [system_info_server]: System info server start
```

```bash
> ros2 topic echo /memory
mem_total: 7828516
mem_free: 2581800
mem_available: 5983240
buffers: 351876
cached: 2381500
swap_total: 3914256
swap_free: 3911748
---
```

## Parameters

| Parameter | Type | Default Value | Description                      |
| --------- | ---- | ------------- | -------------------------------- |
| interval  | int  | 5             | Sampling interval time (seconds) |

Example configuration:

```yaml
cpu_monitor:
  ros__parameters:
    interval: 1
memory_monitor:
  ros__parameters:
    interval: 1
disk_monitor:
  ros__parameters:
    interval: 10
temperature_monitor:
  ros__parameters:
    interval: 1
battery_monitor:
  ros__parameters:
    interval: 1
swap_monitor:
  ros__parameters:
    interval: 1
```

Run system monitor with parameters:

```bash
ros2 run qrb_ros_system_monitor qrb_ros_system_monitor --ros-args --params-file demo_params.yaml
```
