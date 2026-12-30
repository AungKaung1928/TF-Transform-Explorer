# TF Transform Explorer

[![ci](https://github.com/AungKaung1928/TF-Transform-Explorer/actions/workflows/ci.yml/badge.svg)](https://github.com/AungKaung1928/TF-Transform-Explorer/actions/workflows/ci.yml) [![license: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE) [![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue)](.github/workflows/ci.yml)

ROS 2 Humble package for a TurtleBot3 Burger in Gazebo Harmonic: SLAM, Nav2 patrol, a TF anomaly detector that publishes its own `TFDiagnostics` message, and a Nav2 keepout costmap plugin. One launch file starts all of it; 12 patrol goals reached in two 50 s windows, 0 aborts.

## Measured (Gazebo Harmonic, 2026-09-05)

Laptop: Ubuntu 22.04, ROS 2 Humble, gz-harmonic 8.15, Intel Iris Xe (no discrete GPU). Two runs of ~2 min each, all stages up, RTF ~1. Measured before the Nav2 acceleration limit was lowered from 2.5 to 1.0 m/s² (2026-12-28) to match the simulated base; not measured again since.

| Signal | Value |
|--------|-------|
| `/scan` | 4.5–4.8 Hz (gpu_lidar configured at 5 Hz) |
| `/odom` | 25–27 Hz |
| `/cmd_vel` (Nav2 → sim) | 20.0 Hz |
| Nav2 lifecycle | bt_navigator, controller, planner, behavior servers all `active` |
| Patrol | 12 random goals reached in two 50 s sample windows, 0 aborts observed |
| `/tf_diagnostics` | `map → odom`, `odom → base_link`, `map → base_link` all `is_healthy: true` |


## Quick start

Ubuntu 22.04, [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), Gazebo Harmonic (Gazebo Classic must not be installed alongside it, both ship `/usr/bin/gz`). No GPU needed.

```bash
# first time only: the Gazebo package server, then the packages
sudo apt install -y curl lsb-release gnupg
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic ros-humble-ros-gzharmonic ros-humble-turtlebot3-description \
    ros-humble-xacro ros-humble-nav2-bringup ros-humble-slam-toolbox

source /opt/ros/humble/setup.bash
mkdir -p ~/tf_explorer_ws/src && cd ~/tf_explorer_ws/src
git clone https://github.com/AungKaung1928/TF-Transform-Explorer.git tf_explorer
cd ~/tf_explorer_ws
colcon build --symlink-install --packages-select tf_explorer
source install/setup.bash
ros2 launch tf_explorer tf_explorer.launch.py                          # Gazebo window + RViz
ros2 launch tf_explorer tf_explorer.launch.py rviz:=false              # Gazebo window only
ros2 launch tf_explorer tf_explorer.launch.py gui:=false               # RViz only, Gazebo runs without a window
ros2 launch tf_explorer tf_explorer.launch.py gui:=false rviz:=false   # no windows
# Start-up schedule: spawn 3 s, SLAM 8 s, own nodes 9 s, Nav2 nodes 10 s, RViz 12 s,
# Nav2 start request 16 s (10 s + nav2_activate_delay 6 s). patrol_node asks for its first
# goal at 24 s (9 s + startup_delay 15 s) and retries every 2 s until Nav2 is active.
```

`gui:=false` starts the Gazebo server only (`-s`): the robot, physics and lidar still run. On a laptop without a graphics card the Gazebo window was the largest load (one reading on 2026-12-30 with both windows open, 8 CPU threads, Intel Iris Xe: 124 % of one thread, RViz 27 %), so this is the lighter way to watch the robot in RViz.

Before relaunching, `pkill -9 -f "gz sim"`: two `gz sim` servers on one bus corrupt `/clock`, `/odom` and `/tf`.

## Tests

```bash
colcon test --packages-select tf_explorer && colcon test-result --verbose
```

CI runs the build and these gtests in a `ros:humble` container on every push:

- KeepoutLayer: cost marking (partly off-map zone, zone fully off the map, update-window bounds); enabled through Nav2's own flag; planner and controller wait until the zone is drawn after start-up, a map resize or a costmap clear; reads its zone from parameters
- TF anomaly detector on live `/tf`: missing, fresh, 1 m jump, 5 s stale, 5 s in the future, static and unstamped `map -> odom`; no `/clock` under `use_sim_time`, and a `/clock` that stops
- TF lab (`test_tf_lab_missing_link`): without `odom -> base_link`, `map -> odom` stays healthy and `map -> base_link` is MISSING; broadcasting it makes the chain healthy
- Patrol node against a fake `navigate_to_pose` server: goes on after a rejected goal, a finished goal, a late server and a server that dies during a goal
- TF monitor: `/pose_history` carries the odometry frame and keeps only the newest 100 poses
- Log of both TF nodes: every missing transform is named, not only the first one
- Wiggle recovery on `/cmd_vel`: alternates, ends on the last right turn, then stops; also stops when it is interrupted in the middle of a turn
- Frame broadcaster through a tf2 buffer: static mount offset, rotating sensor is a unit yaw that turns
- Own parameters: a change after start-up is refused

## How it works

![TF tree: map -> odom (slam_toolbox) -> base_footprint (Gazebo diff-drive) -> base_link -> wheels, caster, imu, base_scan (robot_state_publisher) and sensor_mount -> rotating_sensor (frame_broadcaster_node)](docs/tf_tree.svg)

The tree as configured: `scripts/plot_tf_tree.py` reads it from the SLAM config, the URDF and the broadcaster source, and CI fails if the figure and the code disagree. Not a recorded `view_frames`.

| Node | Purpose |
|------|---------|
| `tf_monitor_node` | Logs TF transforms every 2 seconds |
| `frame_broadcaster_node` | Publishes custom static/dynamic frames |
| `tf_anomaly_detector` | Detects stale/jumping transforms, publishes TFDiagnostics |
| `patrol_node` | Sends random Nav2 goals continuously |
| `simple_wiggle_recovery` | Standalone wiggle behavior (optional) |

The robot is spawned from `description/turtlebot3_burger.urdf.xacro`; `config/gz_bridge.yaml` bridges `/scan /odom /tf /joint_states /imu /clock /cmd_vel`. Message fields, the keepout plugin config, tunable parameters and troubleshooting: [docs/DETAILS.md](docs/DETAILS.md).

## License

MIT, see LICENSE.
