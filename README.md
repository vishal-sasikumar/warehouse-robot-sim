# Warehouse Robot Simulation: SLAM, Sensor Fusion and Autonomous Navigation

A TurtleBot3 Burger maps a simulated warehouse with Cartographer SLAM, localizes on the saved map with AMCL, and autonomously visits a sequence of shelf locations with Nav2. Heading drift from wheel slip is removed with an EKF that fuses wheel odometry with the IMU gyro.

**Stack:** ROS 2 Jazzy · Gazebo Harmonic · Cartographer · Nav2 (AMCL, Regulated Pure Pursuit) · robot_localization (EKF) · Python (`nav2_simple_commander`) · Ubuntu 24.04 on WSL2

<p align="center">
  <img src="docs/demo.gif" width="560" alt="Autonomous shelf mission demo">
  <br>
  <em>Autonomous 5-shelf mission in RViz (4× speed): the robot localizes on the SLAM map, plans around the shelves, and visits A1 → A2 → C2 → C1 → Home.</em>
</p>

---

## Results

### Autonomous shelf mission: 5/5 stops reached

| Stop | Result | Time |
|---|---|---|
| Shelf A1 | ✅ reached | 29 s |
| Shelf A2 | ✅ reached | 21 s |
| Shelf C2 (cross-aisle) | ✅ reached | 36 s |
| Shelf C1 | ✅ reached | 18 s |
| Home | ✅ reached | 29 s |
| **Total** | **5/5** | **141 s** |

### EKF sensor fusion vs. wheel odometry (same route, compared to Gazebo ground truth)

| Odometry source | Heading error | Position error |
|---|---|---|
| Wheel odometry only | **21.2°** | 0.20 m |
| EKF (wheel speed + IMU gyro) | **≈ 0.0°** | **0.08 m** |

### Mapping
- Saved map: 296 × 220 cells at 0.05 m/cell (14.8 × 11.0 m), covering a 14 × 10 m warehouse with 8 shelf units and 3 pallets
- Built autonomously by a 13-waypoint exploration script with obstacle recovery

---

## Architecture

```mermaid
flowchart TB
    subgraph SIM[Gazebo Harmonic]
        W[Warehouse world<br/>walls, 8 shelves, pallets]
        R[TurtleBot3 Burger SDF<br/>LDS lidar, IMU, diff drive]
    end

    R -- "/scan /odom /imu<br/>/joint_states /clock" --> B[ros_gz_bridge]
    B -- "/cmd_vel" --> R

    B --> EKF[robot_localization EKF<br/>wheel vx + IMU yaw rate]
    EKF -- "TF odom → base_footprint" --> TF[(TF tree)]
    RSP[robot_state_publisher<br/>URDF] -- "TF base_footprint → base_scan, imu_link" --> TF

    subgraph MAP[Mode 1: Mapping]
        C[Cartographer 2D SLAM<br/>scan matching] --> OG[Occupancy grid] --> MS[map_saver_cli]
        MD[map_drive.py<br/>13-waypoint route]
    end

    subgraph NAV[Mode 2: Navigation]
        MSV[map_server] --> AMCL[AMCL<br/>TF map → odom]
        AMCL --> NAV2[Nav2: planner, RPP controller,<br/>costmaps, behavior tree]
        WN[waypoint_navigator.py<br/>shelf mission] --> NAV2
    end

    B -- /scan --> C
    B -- /scan --> AMCL
    TF --> C
    TF --> NAV2
    NAV2 -- /cmd_vel --> B
    MD -- /cmd_vel --> B
```

---

## Engineering problems solved

| Symptom | Root cause | Fix |
|---|---|---|
| `/scan`, `/odom` listed but no data; robot never moved | Spawned the plain URDF, which has no Gazebo sensor or drive plugins | Spawn `turtlebot3_gazebo` `model.sdf` (lidar, IMU, diff drive) and add `gz-sim-sensors-system` (ogre2) to the world |
| Cartographer: `"base_scan" ... frame does not exist` | Jazzy TB3 URDF contains a literal `${namespace}` placeholder, so frames were published as `${namespace}base_scan` | Strip the placeholder when loading the URDF in the launch file |
| Smeared, rotated SLAM map | Wheel odometry accumulated ~28° heading drift from slip during in-place turns | Cartographer switched to scan matching (`use_odometry = false`, online correlative matching); mapping script steers by the SLAM pose (`map → base_footprint`) instead of raw odometry |
| Robot kept driving after the script was stopped | Gazebo's diff drive holds the last velocity; Ctrl+C killed ROS before the stop command was sent | Disabled rclpy's signal handler so the final zero-velocity command is always published |
| Mapping script stuck forever at "obstacle ahead" | No recovery behavior | Back off for 2 s, then skip the blocked waypoint after 4 s |
| RViz did not show the saved map | `map_server` publishes once with Transient Local durability, and RViz subscribed as Volatile | Set the RViz Map display to Transient Local |
| AMCL started ~0.7 m off | The Cartographer map origin is offset from the Gazebo world origin | Measured the spawn pose in the map frame (`tf2_echo`) and set it as AMCL's `initial_pose` |
| AMCL heading drifted ~20° after turns | Same wheel-slip yaw error, fed into AMCL's motion model | **EKF fusing wheel speed with the IMU gyro** (table above); also tuned AMCL motion noise and slowed in-place rotation |

---

## Repository layout

```
warehouse_simulation/
├── worlds/warehouse.world            # 14x10 m warehouse: walls, 8 shelf units, 3 pallets
├── launch/
│   ├── warehouse_tb3.launch.py       # Gazebo, robot, bridge, robot_state_publisher, EKF
│   ├── cartographer.launch.py        # SLAM + RViz (mapping mode)
│   └── nav2.launch.py                # map_server + AMCL + Nav2 + RViz (navigation mode)
├── config/
│   ├── cartographer.lua              # 2D SLAM, scan matching
│   ├── ekf.yaml                      # wheel vx + IMU yaw-rate fusion
│   ├── nav2_params.yaml              # AMCL, RPP controller, costmaps tuned for the Burger
│   ├── warehouse.rviz / nav2.rviz
├── maps/warehouse_map.{pgm,yaml}     # saved SLAM map
├── scripts/map_drive.py              # autonomous mapping route with recovery
└── warehouse_simulation/waypoint_navigator.py   # shelf-visiting mission (nav2_simple_commander)
```

---

## How to run

**Requirements:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, and these packages:
```bash
sudo apt install ros-jazzy-turtlebot3* ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-cartographer-ros ros-jazzy-robot-localization \
  ros-jazzy-nav2-simple-commander
```

**Build:**
```bash
mkdir -p ~/warehouse_ws/src && cd ~/warehouse_ws/src
git clone https://github.com/vishal-sasikumar/warehouse-robot-sim.git warehouse_simulation
cd ~/warehouse_ws && colcon build --packages-select warehouse_simulation
source install/setup.bash
export TURTLEBOT3_MODEL=burger GZ_PARTITION=warehouse_sim GZ_IP=127.0.0.1
```
(On WSL2 without GPU passthrough, also `export LIBGL_ALWAYS_SOFTWARE=1`.)

**Navigation demo (uses the saved map):**
```bash
# Terminal 1: simulation
ros2 launch warehouse_simulation warehouse_tb3.launch.py
# Terminal 2: localization + navigation + RViz
ros2 launch warehouse_simulation nav2.launch.py
# Terminal 3: shelf mission
ros2 run warehouse_simulation waypoint_navigator
```
You can also send single goals with **2D Goal Pose** in RViz.

**Rebuild the map (optional):**
```bash
# Terminal 1: simulation
ros2 launch warehouse_simulation warehouse_tb3.launch.py
# Terminal 2: SLAM
ros2 launch warehouse_simulation cartographer.launch.py
# Terminal 3: autonomous mapping route
python3 scripts/map_drive.py
# Then save
ros2 run nav2_map_server map_saver_cli -f maps/warehouse_map \
  --ros-args -p map_subscribe_transient_local:=false -p use_sim_time:=true
```

---

## Author
Vishal Sasikumar, MS Robotics & Autonomous Systems (AI Track), Arizona State University
