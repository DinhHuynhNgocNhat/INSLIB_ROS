# inslib_ros

ROS 2 (Jazzy) wrapper for the INSLIB `nav_suite` filters.
M1 scope: IMU + GNSS in, `nav_msgs/Odometry` + TF out. License AGPL-3.0-or-later.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/INSLIB_ROS && git submodule update --init --recursive
mkdir -p ~/inslib_ws/src && ln -s ~/INSLIB_ROS/ros/inslib_ros ~/inslib_ws/src/inslib_ros
cd ~/inslib_ws
colcon build --packages-select inslib_ros
colcon test --packages-select inslib_ros && colcon test-result --verbose
source install/setup.bash
```

## Run with a dataset

```bash
pip install rosbags
python3 ~/INSLIB_ROS/ros/inslib_ros/scripts/csv_to_rosbag.py \
    ~/INSLIB_ROS/datasets/pedestrian/07_outdoor_only ~/bags/pedestrian_07
ros2 launch inslib_ros inslib.launch.py          # terminal 1 (node + RViz)
ros2 bag play ~/bags/pedestrian_07 --clock       # terminal 2
```

## Topics

| Direction | Topic | Type | Frame |
|---|---|---|---|
| in | `imu/data` | `sensor_msgs/Imu` | body FLU, specific force |
| in | `gnss/fix` | `sensor_msgs/NavSatFix` | WGS84, covariance ENU |
| in (opt.) | `gnss/vel` | `geometry_msgs/TwistWithCovarianceStamped` | ENU, `gnss.use_vel: true` |
| out | `~/odometry` | `nav_msgs/Odometry` | `map` (ENU) to `base_link` (FLU) |
| out | `~/pose`, `~/path` | `PoseStamped`, `Path` | `map` |
| out | `~/fix` | `sensor_msgs/NavSatFix` | fused lat/lon/h |
| out | TF | `map` to `base_link` | |

## Conventions

All FRD/NED <-> FLU/ENU conversions live in `src/frame_conv.cpp` (tested in
`test/test_frame_conv.cpp`). Time: `header.stamp` -> int64 µs; `dt` clamped to
[0, 0.5] s; time going backwards resets the filter.

## Parameters

See `config/inslib.yaml`. Filter keys follow `datasets/*/config.yaml`
(`imu.*`, `gnss.*`, `init_stddev.*`). List elements must all be doubles.