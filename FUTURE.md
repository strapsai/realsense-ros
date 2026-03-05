# FUTURE.md — realsense-ros

> Official Intel RealSense ROS2 driver — connects to Intel D400-series depth cameras (D435i, D455, etc.) and publishes RGB, depth, IR, IMU streams as standard ROS2 topics.
> Last updated: 2026-03-05

## Purpose
Hardware driver for Intel RealSense D400-series RGBD cameras. Provides color, depth, infrared, and IMU streams as `sensor_msgs` topics. Used for close-range depth sensing, casualty visual inspection, and RGB image capture on Spot robots. This is an upstream Intel official package. Part of the sensing subsystem.

## Sub-Packages

| Package | Description |
|---------|-------------|
| `realsense2_camera` | Main driver — camera node, publishers, dynamic parameters |
| `realsense2_camera_msgs` | Custom message types (`IMUInfo`, `Extrinsics`, `Metadata`) |
| `realsense2_description` | URDF/mesh descriptions for D415, D435, D435i, D455, L515, T265 |

## Nodes

| Node Name | Purpose |
|-----------|---------|
| `realsense2_camera_node` (composable) | Primary camera node — manages sensor streams, publishes topics |
| `realsense2_camera_node` (standalone) | Same, but as standalone process via `rs_launch.py` |

Launched via `rs_launch.py` which creates a `ComposableNodeContainer` or loads the component into an existing container.

## Design Pattern

**composable node + librealsense2 pipeline:**
- `RealSenseNodeFactory` creates the appropriate node based on camera model
- `BaseRealSenseNode` manages librealsense2 pipeline: opens device → configures streams → starts capture → callbacks → publish
- All stream parameters (resolution, fps, format, enabled) are declared as dynamic ROS2 parameters — changeable at runtime via `ros2 param set`
- Per-sensor `RosSensor` objects manage individual sensor streams (color, depth, IR, motion)
- `ProfileManager` handles resolution/fps profile selection

**Stream naming convention:**
- Topic: `/{camera_name}/{stream_type}/{encoding}` e.g., `/camera/color/image_raw`
- camera_info: `/{camera_name}/{stream_type}/camera_info`
- TF frames: `/{camera_name}_{stream}_frame` and `/{camera_name}_{stream}_optical_frame`

## ROS Interfaces

### Publishers (default camera_name=`camera`, camera_namespace=`camera`)

| Topic | Type | Notes |
|-------|------|-------|
| `/{ns}/color/image_raw` | `sensor_msgs/Image` | BGR8 color image |
| `/{ns}/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | Compressed (via image_transport) |
| `/{ns}/color/camera_info` | `sensor_msgs/CameraInfo` | Intrinsics/extrinsics |
| `/{ns}/depth/image_rect_raw` | `sensor_msgs/Image` | 16UC1 depth (millimeters) |
| `/{ns}/depth/camera_info` | `sensor_msgs/CameraInfo` | |
| `/{ns}/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | Depth aligned to color frame |
| `/{ns}/infra1/image_rect_raw` | `sensor_msgs/Image` | Left infrared |
| `/{ns}/infra2/image_rect_raw` | `sensor_msgs/Image` | Right infrared |
| `/{ns}/imu` | `sensor_msgs/Imu` | IMU (D435i/D455 only) |
| `/{ns}/accel/imu_info` | `realsense2_camera_msgs/IMUInfo` | |
| `/{ns}/extrinsics/depth_to_color` | `realsense2_camera_msgs/Extrinsics` | |
| `/{ns}/metadata` | `realsense2_camera_msgs/Metadata` | Frame metadata |

### Services
| Service | Type | Notes |
|---------|------|-------|
| `/{ns}/device_info` | `realsense2_camera_msgs/DeviceInfo` | Serial, firmware, camera model |

### Parameters (key ones)

| Param | Default | Description |
|-------|---------|-------------|
| `camera_name` | `camera` | Camera node name and TF prefix |
| `camera_namespace` | `camera` | Topic namespace |
| `serial_no` | `''` | Camera serial number (empty = first device) |
| `enable_color` | `true` | Enable RGB stream |
| `enable_depth` | `true` | Enable depth stream |
| `enable_infra1` / `enable_infra2` | `false` | Enable IR streams |
| `enable_gyro` / `enable_accel` | `false` | Enable IMU |
| `rgb_camera.color_profile` | `'640x480x30'` | Resolution × FPS |
| `depth_module.depth_profile` | `'640x480x30'` | |
| `align_depth.enable` | `false` | Align depth to color frame |
| `pointcloud.enable` | `false` | Publish pointcloud |
| `initial_reset` | `false` | Hardware reset on startup |
| `unite_imu_method` | `0` | IMU interpolation: 0=none, 1=copy, 2=linear_interpolation |

## Launch Files

```bash
# Default launch (color + depth, 640x480x30)
ros2 launch realsense2_camera rs_launch.py

# High resolution with depth alignment
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=d435i \
  rgb_camera.color_profile:=1280x720x30 \
  align_depth.enable:=true \
  enable_gyro:=true enable_accel:=true

# Specific camera by serial number
ros2 launch realsense2_camera rs_launch.py serial_no:=_123456789
```

## Config Files
No YAML params files in repo. All configuration via launch arguments. Custom launch files in project should supply config via `parameters=` dict.

## Key Dependencies

| Dependency | Usage |
|------------|-------|
| `librealsense2` | Intel RealSense SDK; must be installed from Intel ppa or source |
| `image_transport` | Compressed/raw transport for image streams |
| `diagnostic_updater` | Hardware health diagnostics |

## Build Notes

```bash
# Install librealsense2 first:
sudo apt-key adv --keyserver keys.gnupg.net --recv-key F6E65AC044F831AC
sudo add-apt-repository "deb https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main"
sudo apt install librealsense2-dkms librealsense2-utils librealsense2-dev

colcon build --packages-up-to realsense2_camera
```

## Known Issues

| Severity | Description |
|----------|-------------|
| High | Requires `librealsense2` firmware-compatible version. Firmware mismatch causes silent stream failure or crash. Always verify with `rs-fw-update --check-update`. |
| Medium | `align_depth.enable=true` significantly increases CPU load (~30% on i7). Disable when not needed. |
| Medium | USB3.0 required for 1080p/60fps or dual streams. USB2.0 limits to 480p/30fps. |
| Low | `serial_no` must be prefixed with `_` (underscore) when passed as ROS2 string param to avoid YAML integer parsing issues |
| Info | Upstream Intel official package. Do not fork — use as-is. Pin to a release matching the installed `librealsense2` SDK version. |
