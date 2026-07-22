# RSAIRY to Livox Bridge

This package adapts RoboSense RSAIRY ROS2 topics to the Livox CustomMsg input path used by FAST-LIO2.

It does not modify FAST-LIO2 source code. The bridge converts:

- `/rslidar_points` (`sensor_msgs/msg/PointCloud2`) to `/livox/lidar` (`livox_ros_driver2/msg/CustomMsg`)
- `/rslidar_imu_data` (`sensor_msgs/msg/Imu`) to `/livox/imu` (`sensor_msgs/msg/Imu`)

## Required rslidar_sdk Build Options

`rslidar_sdk` must publish:

- point fields: `x`, `y`, `z`, `intensity`, `ring`, `timestamp`
- RSAIRY IMU topic: `/rslidar_imu_data`

This workspace sets:

```cmake
set(POINT_TYPE XYZIRT)
option(ENABLE_IMU_DATA_PARSE "Enable imu data parse" ON)
```

## Point Conversion

The bridge uses the RSAIRY per-point absolute `timestamp` field:

```text
CustomMsg.header.stamp = first valid point timestamp
CustomMsg.timebase = first valid point timestamp in ns
CustomPoint.offset_time = (point_timestamp - first_timestamp) in ns
CustomPoint.line = ring
CustomPoint.reflectivity = clamp(intensity, 0, 255)
CustomPoint.tag = 0x10
```

FAST-LIO2's Livox preprocess divides `offset_time` by `1e6`, so `offset_time` must be in ns.

## IMU Conversion

The RSAIRY SDK outputs acceleration in g and gyro in rad/s. By default:

```yaml
imu_acc_scale: 9.80665
imu_gyro_scale: 1.0
imu_acc_transform: identity
imu_gyro_transform: identity
```

If measured axes require correction, change the transforms in `config/bridge.yaml`, not FAST-LIO2 source.

## Launch

From workspace root:

```bash
source install/setup.bash
ros2 launch rsairy_to_livox_bridge rsairy_fastlio_bridge_launch.py
```

Without RViz:

```bash
ros2 launch rsairy_to_livox_bridge rsairy_fastlio_bridge_launch.py rviz:=false
```

## Runtime Checks

```bash
ros2 topic hz /rslidar_points
ros2 topic hz /rslidar_imu_data
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /livox/lidar --once
```

Expected bridge log:

```text
Livox cloud: in=... out=... duration=0.09...s first=... last=...
```

If `/livox/lidar` is empty, check that `rslidar_sdk` was built with `POINT_TYPE=XYZIRT` and that the input cloud has a `timestamp` field.

## PCD Map Processing for Nav2

After saving a FAST-LIO map, run the offline processor:

```bash
source install/setup.bash
ros2 launch rsairy_to_livox_bridge pcd_map_processor_launch.py
```

Default input/output:

```text
input:        /home/lwm/clean_fastlio2/rsairy_map.pcd
filtered pcd: /home/lwm/clean_fastlio2/rsairy_map_filtered_local.pcd
nav2 yaml:    /home/lwm/clean_fastlio2/rsairy_map_local.yaml
nav2 image:   /home/lwm/clean_fastlio2/rsairy_map_local.pgm
```

Processing chain:

- voxel downsample the raw PCD first
- build a local `ground_z(x, y)` height map directly from each XY cell's local z distribution
- compute each point's `height_above_ground`
- remove the ground layer
- filter the near-ground layer strictly with radius, grid counting, and vertical support
- filter the normal obstacle layer mildly
- project the remaining points to a counted 2D occupancy grid for Nav2 map_server

For the current RSAIRY/FAST-LIO map, z is inverted relative to a usual z-up map:

```yaml
z_axis_up: false
floor_estimate_lowest_peak: false
```

The processor therefore treats higher z as closer to the floor before computing local height above ground.

Current default uses local height mapping:

```yaml
ground_filter_method: local_height_map
local_ground_grid_resolution: 0.20
local_ground_quantile: 0.2
local_ground_min_points_per_cell: 5
floor_clearance: 0.12
near_layer_max_height: 0.25
max_obstacle_height: 1.20
near_radius_search: 0.14
near_radius_min_neighbors: 6
vertical_support_min_height: 0.25
map_min_points_per_cell: 3
map_neighbor_count_radius: 1
map_min_points_in_neighborhood: 10
```

The map count thresholds are applied only when generating the 2D map. The filtered PCD keeps its points, while isolated projected cells are rejected before obstacle inflation.

Tune parameters in `config/pcd_map_processor.yaml`. In `local_height_map` mode, `auto_floor_z` and `floor_z` are not used for ground extraction; they only apply to `plane` and `height` fallback modes.
