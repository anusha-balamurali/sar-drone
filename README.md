# Autonomous SAR Drone — ROS 2 + Gazebo Harmonic

> Mini-Project | Mobile and Autonomous Robots (UE23CS343BB7) | PES University

A fully autonomous Search and Rescue drone simulation. The drone takes off, performs a lawnmower grid search over a simulated disaster zone, detects victims using computer vision, drops supply kits autonomously, and displays a real-time live path map — all without human input after launch.

---

## Demo



**Video:** [Google Drive Link](https://drive.google.com/drive/folders/1tpqUVimxN7ZvxM4RNNbewk5mm6-8-QGz?usp=sharing )

---

## Features

- Autonomous lawnmower grid search covering the entire disaster zone
- Real-time victim detection using OpenCV HSV colour segmentation
- Autonomous supply kit delivery with 4-phase rescue state machine
- Live matplotlib path map showing drone trail, victim markers, and kit drops
- `nav_msgs/Path` topic published for RViz2 visualisation
- Dual-layer deduplication to prevent false victim counts
- Kit false-positive suppression via `/sar/drop_flag` topic
- Independent mission manager node for audit and obstacle monitoring

---

## System Workflow

1. Drone takes off and follows a lawnmower search pattern 
2. Camera continuously captures frames 
3. Victim detection is performed using HSV-based OpenCV pipeline 
4. Valid detections pass cooldown and deduplication checks 
5. Drone drops a medical kit near the victim 
6. Mission manager validates and logs the detection 
7. Drone continues until all victims are covered 

## System Architecture

```
Gazebo Harmonic (Physics + Sensors)
        |
   ros_gz_bridge
        |
   ┌────┴──────────────────────────────┐
   │           ROS 2 Topics            │
   │  /odom  /camera/image_raw  /scan  │
   │  /cmd_vel  /sar/victim_alert      │
   │  /sar/drop_flag  /sar/drone_path  │
   └────┬──────────┬────────────┬──────┘
        │          │            │
drone_controller  victim_detector  mission_manager
(flight + map)   (OpenCV vision)  (audit + LiDAR)
```

---

## Sensors

| Sensor | Topic | Rate | Purpose |
|---|---|---|---|
| RGB Camera | `/camera/image_raw` | 30 fps | Victim detection (primary) |
| IMU | `/imu/data` | 100 Hz | Attitude monitoring |
| LiDAR | `/scan` | 10 Hz | Obstacle warning (360°) |
| Depth Camera | `/depth_camera` | 15 fps | Altitude extension point |
| Odometry Plugin | `/odom` | 50 Hz | Position feedback for all nodes |

---

## ROS 2 Package

**Package name:** `sar_drone`

```
ros2_ws/src/sar_drone/
├── scripts/
│   ├── drone_controller.py     # Flight control + live path map
│   ├── victim_detector.py      # OpenCV victim detection + HUD
│   └── mission_manager.py      # Alert monitoring + status reports
├── launch/
│   └── sar_simulation.launch.py
├── worlds/
│   └── disaster_world.sdf      # Full Gazebo world with drone + sensors
├── urdf/
│   └── sar_drone_urdf.xacro    # Drone URDF model
├── CMakeLists.txt
└── package.xml
```

---

## Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Harmonic
- ros_gz_bridge

```bash
sudo apt install ros-humble-ros-gz-bridge ros-humble-cv-bridge python3-opencv
pip install matplotlib --break-system-packages
```

---

## Setup & Run

### 1. Clone and build

```bash
cd ~/ros2_ws/src
git clone https://github.com/anusha-balamurali/sar-drone.git
cd ~/ros2_ws
colcon build --packages-select sar_drone
source install/setup.bash
```

### 2. Terminal 1 — Launch Gazebo world

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch sar_drone sar_simulation.launch.py
```

Wait for Gazebo to fully open and the drone to be visible.

### 3. Terminal 2 — Start victim detector

```bash
source ~/ros2_ws/install/setup.bash
ros2 run sar_drone victim_detector
```

Wait for `Victim Detector online.` and the camera window to open.

### 4. Terminal 3 — Start mission

```bash
source ~/ros2_ws/install/setup.bash
ros2 run sar_drone mission_manager & ros2 run sar_drone drone_controller
```

The live path map opens, the drone takes off, and the full autonomous mission begins.

### Optional — RViz2 path visualisation

```bash
source ~/ros2_ws/install/setup.bash
rviz2
# Add → By topic → /sar/drone_path → Path | Fixed Frame: odom
```

---

## Live Path Map Legend

| Symbol | Meaning |
|---|---|
| Blue line | Actual flown path (updates every 0.5 s) |
| Orange dot | Current drone position |
| Red star | Victim detected by camera |
| Green cross | Supply kit successfully dropped |
| Dashed lines | Planned lawnmower grid |
| Green square | Home / spawn point (0, 0) |

---

## Key Parameters

| Parameter | Value |
|---|---|
| Search zone | x: -14 to +15 m, y: -15 to +10 m |
| Cruise altitude | 4.0 m |
| Descent altitude (kit drop) | 1.5 m |
| Waypoint spacing | 3.5 m |
| Dedup radius | 3.0 m |
| Detection cooldown | 10 seconds |
| Kit exclusion radius | 2.5 m |
| Victims in world | 4 |
| Supply kits | 4 |

---


## Troubleshooting

**No executable found**
```bash
chmod +x ~/ros2_ws/src/sar_drone/scripts/*.py
colcon build --packages-select sar_drone
```

**Duplicate package error**
```bash
rm -rf ~/ros2_ws/src/"sar_drone (2)"
colcon build --packages-select sar_drone
```

**Map window does not open**
```bash
sudo apt install python3-tk -y
# or change line 7 of drone_controller.py: matplotlib.use('Qt5Agg')
```

**Check all topics are live**
```bash
ros2 topic list
ros2 topic hz /sar/drone_path   # should show ~2 Hz
```

---

## License

MIT License — see [LICENSE](LICENSE) for details.
