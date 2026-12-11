<div align="center">

![ROS 2 TB3 Waffle Rover Banner](docs/images/banner.svg)

<br/>

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-FF6C00?style=for-the-badge&logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Nav2](https://img.shields.io/badge/Navigation-Nav2%20%2B%20SLAM-0EA5E9?style=for-the-badge)](https://docs.nav2.org/)
[![ESP32](https://img.shields.io/badge/Firmware-ESP32%20%7C%20PlatformIO-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://platformio.org/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![C++](https://img.shields.io/badge/C%2B%2B-Arduino%20ESP32-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)](https://isocpp.org/)

<p>
  <strong>An end-to-end Sim-to-Real 2WD differential-drive autonomous mobile robot built with ROS 2 Jazzy, Gazebo Harmonic, Nav2, and custom ESP32 Wi-Fi UDP firmware.</strong>
</p>

[Overview](#-overview) •
[Simulations & RViz2](#-simulations--rviz2-visualizations) •
[Architecture](#-system-architecture) •
[Hardware & Wiring](#-hardware--electrical-architecture) •
[Quick Start](#-quick-start) •
[Engineering Decisions](#-engineering-decisions--lessons-learned) •
[Roadmap](#-roadmap)

</div>

---

## 🚀 Overview

`ros2-tb3-waffle-rover` is a full-stack mobile robotics platform engineered to bridge **physics simulation** and **low-cost embedded hardware** through a unified ROS 2 Jazzy interface.

The same ROS 2 control and telemetry topics (`/cmd_vel`, `/odom`, `/tf`, `/joint_states`) drive both:
1. **Digital Twin Simulation** — A modular TurtleBot3 Waffle-inspired URDF/Xacro model with STL visual/collision meshes running in **Gazebo Harmonic**, bridged with `ros_gz_bridge`, mapped via **`slam_toolbox`**, and navigated autonomously with **AMCL + Nav2** inside a 6 m × 6 m walled test room (`worlds/room.sdf`).
2. **Physical 2WD Hardware Rover** — A differential-drive rover powered by an **ESP32 DevKit V1**, **L298N Dual H-Bridge**, **100 RPM BO geared motors**, and an **HC-SR04 ultrasonic sensor**, communicating wirelessly with ROS 2 over an onboard **ESP32 Wi-Fi SoftAP UDP bridge** (`192.168.4.1:8888`) or tethered USB serial (`/dev/ttyUSB0`).

### Key Highlights
- **Zero-Router Wireless Telemetry (`wifi_bridge`):** Low-latency UDP control from an Ubuntu ROS 2 host directly to the ESP32 SoftAP, streaming `/cmd_vel` commands and publishing `/odom`, `/tf`, `/joint_states`, and `/ultrasonic` (`sensor_msgs/msg/Range`, 5 Hz) for live RViz2 tracking.
- **Closed-Loop S-Pattern Coverage (`lawnmower`):** Autonomous boustrophedon coverage node running at 20 Hz using closed-loop `/odom` yaw targets (`±π/2` rad turns), ultrasonic obstacle bypass, and live `/lawnmower_path` (`nav_msgs/msg/Path`) rendering in RViz2.
- **Verified SLAM & Nav2 Stack:** Includes `slam.launch.py` + `mapper_params_online_async.yaml` (`base_frame: base_footprint`), `nav2_params.yaml` (`enable_stamped_cmd_vel: false`), and AMCL localization + autonomous obstacle-avoiding navigation.
- **Multi-Layer Embedded Safety:** Firmware-level `600 ms` UDP watchdog auto-stop, PWM hard cap (`200/255`), `20.0 cm` HC-SR04 forward braking reflex, and a 3× 2.2 kΩ 1:2 voltage divider stepping 5 V `ECHO` down to `3.33 V` for ESP32 GPIO safety.

---

## 🖥 Simulations & RViz2 Visualizations

### 1. Real-Time Hardware & S-Pattern Coverage in RViz2
Running `wifi_robot_bringup.launch.xml` alongside `ros2 run tb3_waffle_serial_bridge lawnmower` visualizes the physical rover's kinematics, `odom → base_footprint` TF, live `15°` HC-SR04 `/ultrasonic` range cone, and parallel S-shaped `/lawnmower_path` trajectory in real time:

![RViz2 Live Coverage Visualization](docs/images/rviz_lawnmower_sim.svg)

### 2. Gazebo Harmonic Digital Twin + SLAM Toolbox & Nav2
Launching `gazebo_sim.launch.xml` opens the 6 m × 6 m walled room (`worlds/room.sdf`) with static obstacles, 360° LiDAR (`/scan`), IMU (`/imu`), and RGB-D camera streams (`/camera/image`, `/camera/depth_image`) feeding `slam_toolbox`, AMCL, and Nav2's inflated costmap:

![Gazebo Harmonic and RViz2 Nav2 Simulation](docs/images/gazebo_nav2_sim.svg)

---

## 🏗 System Architecture

```mermaid
flowchart LR
    subgraph ROS2["Ubuntu Host — ROS 2 Jazzy"]
        A["Teleop / Nav2 / lawnmower"] -->|"/cmd_vel (Twist)"| B{"Transport Bridge"}
        B -->|"Sim Mode"| GZ["ros_gz_bridge + Gazebo Harmonic"]
        B -->|"Hardware Wi-Fi"| W["wifi_bridge (UDP 8888)"]
        B -->|"Hardware USB"| S["serial_bridge (115200 baud)"]
        W -->|"/odom, /tf, /joint_states, /ultrasonic"| RV["RViz2 & /lawnmower_path"]
        GZ -->|"/scan, /imu, /camera/*, /odom, /tf"| SLAM["slam_toolbox / AMCL + Nav2"]
    end

    subgraph HW["Physical 2WD Rover — ESP32 DevKit V1"]
        W <-->|"Wi-Fi SoftAP (192.168.4.1)"| MCU["ESP32 C++ Firmware\n(Watchdog + PWM + Kinematics)"]
        S <-->|"UART"| MCU
        MCU -->|"PWM + Dir (6 GPIO)"| L298["L298N Dual H-Bridge"]
        L298 -->|"OUT1-4"| MOT["2× 100 RPM BO Motors\n(65 mm Wheels)"]
        US["HC-SR04 Ultrasonic"] -->|"3× 2.2kΩ Divider (3.33V)"| MCU
    end
```

### ROS 2 Interface Summary

| Topic | Message Type | Mode | Description |
| :--- | :--- | :---: | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sim & HW | Linear (`vx`) and angular (`wz`) velocity commands |
| `/odom` | `nav_msgs/msg/Odometry` | Sim & HW | Differential-drive pose & twist (`odom → base_footprint`) |
| `/tf` | `tf2_msgs/msg/TFMessage` | Sim & HW | Dynamic transform tree (`map → odom → base_footprint`) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Sim & HW | Wheel joint positions/velocities for `robot_state_publisher` |
| `/ultrasonic` | `sensor_msgs/msg/Range` | Hardware | HC-SR04 front range (`0.02–3.40 m`, `0.26 rad` FOV, 5 Hz) |
| `/lawnmower_path` | `nav_msgs/msg/Path` | Sim & HW | S-pattern trajectory trail sampled every `2 cm` |
| `/scan` | `sensor_msgs/msg/LaserScan` | Simulation | 360° Gazebo LiDAR scan for `slam_toolbox`, AMCL & Nav2 |
| `/imu` | `sensor_msgs/msg/Imu` | Simulation | Gazebo IMU sensor stream |
| `/camera/image` & `/camera/depth_image` | `sensor_msgs/msg/Image` | Simulation | Gazebo RGB & depth camera feeds (+ `/camera/camera_info`) |

---

## 📁 Repository Structure

```text
ros2-tb3-waffle-rover/
├── docs/
│   └── images/
│       ├── banner.svg                        # Project hero banner
│       ├── rviz_lawnmower_sim.svg            # RViz2 live coverage & HC-SR04 visualization
│       ├── gazebo_nav2_sim.svg               # Gazebo Harmonic + SLAM/Nav2 split view
│       ├── wiring_schematic.svg              # Verified electrical & GPIO pinout schematic
│       └── chassis_blueprint.svg             # 300×236 mm mechanical & CoM layout
├── firmware/
│   ├── COLCON_IGNORE                         # Isolates PlatformIO firmware from colcon
│   └── tb3_esp32_driver/                     # PlatformIO C++ project (board: esp32dev)
│       ├── platformio.ini                    # 115200 upload/monitor config
│       └── src/main.cpp                      # Wi-Fi SoftAP UDP, L298N PWM, watchdog, HC-SR04
├── tb3_waffle_serial_bridge/                 # ROS 2 Jazzy ament_python hardware & autonomy pkg
│   ├── config/
│   │   ├── wifi_bridge.yaml                  # 192.168.4.1:8888, r=0.0325 m, L=0.224 m
│   │   └── serial_bridge.yaml                # /dev/ttyUSB0 @ 115200 baud fallback
│   ├── launch/
│   │   ├── wifi_robot_bringup.launch.xml     # Wireless rover + robot_state_publisher + RViz2
│   │   └── real_robot_bringup.launch.xml     # Tethered USB serial bringup
│   └── tb3_waffle_serial_bridge/
│       ├── wifi_bridge.py                    # Bidirectional UDP ↔ ROS 2 bridge (`wifi_bridge`)
│       ├── serial_bridge.py                  # Bidirectional USB Serial bridge (`serial_bridge`)
│       └── lawnmower_node.py                 # Closed-loop /odom coverage node (`lawnmower`)
└── tb3_waffle_vacuum_description/            # ROS 2 Jazzy URDF, Gazebo Harmonic, SLAM & Nav2 pkg
    ├── config/
    │   ├── gz_bridge.yaml                    # ros_gz_bridge topic mappings
    │   ├── mapper_params_online_async.yaml   # slam_toolbox config (base_frame: base_footprint)
    │   └── nav2_params.yaml                  # Tuned Nav2 + AMCL params (r=0.18 m, infl=0.45 m)
    ├── docs/                                 # Inertial & BOM engineering specifications
    ├── launch/
    │   ├── gazebo_sim.launch.xml             # Gazebo Harmonic (room.sdf) + spawn + bridge + RViz2
    │   └── slam.launch.py                    # slam_toolbox online_async launcher (use_sim_time)
    ├── maps/                                 # Saved SLAM occupancy maps (room_map.yaml / .pgm)
    ├── meshes/                               # Visual & collision STL geometry
    ├── urdf/                                 # Modular Xacro (robot, inertials, ros_gz plugins)
    └── worlds/
        └── room.sdf                          # 6 m × 6 m walled room with static obstacles
```

---

## ⚡ Hardware & Electrical Architecture

![Hardware Electrical Architecture](docs/images/wiring_schematic.svg)

### Verified ESP32 GPIO Pinout (Matches `firmware/tb3_esp32_driver/src/main.cpp`)

| Subsystem | Signal | ESP32 GPIO | Destination / Notes |
| :--- | :--- | :---: | :--- |
| **Left Motor (L298N)** | `ENA` (PWM) | `GPIO 32` | Remove `ENA` jumper cap; connect front-row pin |
| **Left Motor (L298N)** | `IN1` / `IN2` | `GPIO 14` / `GPIO 13` | Direction control for physical Left BO motor |
| **Right Motor (L298N)** | `ENB` (PWM) | `GPIO 25` | Remove `ENB` jumper cap; connect front-row pin |
| **Right Motor (L298N)** | `IN3` / `IN4` | `GPIO 26` / `GPIO 27` | Direction control for physical Right BO motor |
| **Ultrasonic (HC-SR04)** | `TRIG` | `GPIO 18` | Direct 3.3 V trigger output |
| **Ultrasonic (HC-SR04)** | `ECHO` | `GPIO 19` | `INPUT_PULLDOWN` via **3× 2.2 kΩ 1:2 divider** (`5.0 V → 3.33 V`) |
| **Status LED** | `LED_PIN` | `GPIO 2` | Blinks 3× on SoftAP ready; ON while driving |
| **Power & Ground** | `GND` | `GND` | Common ground shared with L298N `GND` & battery `(-)` |
| **Power Isolation** | `5V` | *Unconnected* | L298N `5V` screw left **empty**; ESP32 powered via USB/power bank |

### Chassis Footprint & 3-Point Stability Layout

![Chassis Blueprint](docs/images/chassis_blueprint.svg)

### Hardware Bill of Materials (Level-1 Prototype)

| Component | Specification | Qty | Role |
| :--- | :--- | :---: | :--- |
| **ESP32 DevKit V1** | 30-pin Dual-Core Wi-Fi MCU (`esp32dev`) | 1 | Wireless SoftAP UDP comms, PWM drive, HC-SR04 reflex |
| **L298N Motor Driver** | Dual H-Bridge (2 A/ch) | 1 | Differential-drive motor power stage |
| **BO Geared Motors** | Single-shaft, 100 RPM | 2 | Left & right drive actuators |
| **Robot Wheels** | 65 mm diameter (`r = 0.0325 m`) | 2 | Primary drive wheels (`0.224 m` track) |
| **Front Ball Caster** | Omnidirectional caster | 1 | 3-point static stability support |
| **HC-SR04 Sensor** | 2–400 cm ultrasonic rangefinder | 1 | Forward obstacle sensing & `20.0 cm` auto-brake |
| **18650 Li-Ion Pack + Switch** | 2S (7.4 V–8.4 V) + SPST Rocker Switch | 1 set | Isolated motor power rail with physical kill switch |
| **400-pt Breadboard + 2.2 kΩ** | Solderless board + 3× 2.2 kΩ resistors | 1 set | 1:2 voltage divider (`5 V → 3.33 V`) & signal distribution |

---

## 🛠 Quick Start

### 1. Install ROS 2 Jazzy Dependencies & Build
```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-tf2-tools \
  python3-serial

mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Pratyush061/ros2-tb3-waffle-rover.git tb3_waffle_vacuum
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Simulation — Phase A: Build & Save a Map with SLAM (`slam_toolbox`)
```bash
# Terminal 1 — Gazebo Harmonic (loads worlds/room.sdf by default) + ros_gz_bridge + RViz2
source ~/ros2_ws/install/setup.bash
ros2 launch tb3_waffle_vacuum_description gazebo_sim.launch.xml

# Terminal 2 — SLAM Toolbox (online async mapping)
source ~/ros2_ws/install/setup.bash
ros2 launch tb3_waffle_vacuum_description slam.launch.py

# Terminal 3 — Keyboard Teleop (press 'z' to slow to ~0.3 m/s for sharp walls)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
In RViz2, set **Fixed Frame** to `map`, add **LaserScan** (`/scan`, Size `0.05`) and **Map** (`/map`, Durability `Transient Local`), and drive around all corners and obstacles. While Terminals 1 & 2 remain open, save the map in **Terminal 4**:
```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/src/tb3_waffle_vacuum/tb3_waffle_vacuum_description/maps/room_map
```

### 3. Simulation — Phase B: Autonomous Navigation (AMCL + Nav2 + RViz2)
Stop `slam.launch.py`, `teleop_twist_keyboard`, and the old RViz2 window (`Ctrl+C`), then run these 3 terminals:
```bash
# Terminal 1 — Gazebo Harmonic Room (without blank RViz2)
source ~/ros2_ws/install/setup.bash
ros2 launch tb3_waffle_vacuum_description gazebo_sim.launch.xml use_rviz:=false

# Terminal 2 — Full Nav2 Stack (map_server + AMCL + planners; use_composition:=False avoids Jazzy container SIGSEGV)
source ~/ros2_ws/install/setup.bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=true \
  use_composition:=False \
  map:=$HOME/ros2_ws/src/tb3_waffle_vacuum/tb3_waffle_vacuum_description/maps/room_map.yaml \
  params_file:=$HOME/ros2_ws/src/tb3_waffle_vacuum/tb3_waffle_vacuum_description/config/nav2_params.yaml

# Terminal 3 — Official Pre-Configured Nav2 RViz2 (QT_QPA_PLATFORM=xcb fixes Ubuntu 24.04 Wayland drag/zoom glitches)
source /opt/ros/jazzy/setup.bash
QT_QPA_PLATFORM=xcb ros2 launch nav2_bringup rviz_launch.py
```
**In the Nav2 RViz2 window:**
1. Click **`2D Pose Estimate`**, then **click and drag** at the center `(0, 0)` facing `+X` (AMCL publishes `map → odom`, `Navigation` turns green, and costmaps appear).
2. Click **`Nav2 Goal`**, then **click and drag** anywhere inside the white room to send the robot autonomously around the obstacles.
3. *(Camera tip: Press **`m`** for `Move Camera`, use **`Shift` + Left-Drag** to pan in `TopDownOrtho`, or switch **Panels → Views → Type** to `Orbit` for 3D tilt.)*

### 4. Physical Hardware Bringup (Wi-Fi AP UDP or USB Serial)
1. **Flash ESP32 Firmware:** Open `firmware/tb3_esp32_driver/` in its own VS Code window with **PlatformIO** and upload (`board = esp32dev`, `upload_speed = 115200`). *(Unplug HC-SR04 `VCC` from `VIN` while flashing to avoid brownout timeouts.)*
2. **Connect to Rover Wi-Fi AP:** Power the rover ON, connect Ubuntu to the ESP32 SoftAP (`192.168.4.1`), and verify with `ping -c 3 192.168.4.1`.
3. **Launch Wireless Bridge & RViz2:**
   ```bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch tb3_waffle_serial_bridge wifi_robot_bringup.launch.xml
   ```
   *(For tethered USB serial testing on `/dev/ttyUSB0`, launch `real_robot_bringup.launch.xml` instead.)*
4. **Drive Manually or Run Autonomous S-Pattern Coverage:**
   ```bash
   # Option A — Keyboard Teleop
   ros2 run teleop_twist_keyboard teleop_twist_keyboard

   # Option B — Autonomous S-Pattern Coverage (default: 1.2 m × 1.0 m, 0.25 m lanes)
   ros2 run tb3_waffle_serial_bridge lawnmower

   # Option B (Custom Area via ROS 2 Parameters)
   ros2 run tb3_waffle_serial_bridge lawnmower --ros-args \
     -p area_length:=2.0 -p area_width:=1.5 -p strip_width:=0.25 -p linear_speed:=0.22
   ```
   - **Emergency Stop:** Press `Ctrl+C` in the terminal (the ESP32's `600 ms` watchdog halts motors automatically if UDP packets stop, and the physical rocker switch cuts motor power instantly).
   - **RViz2 Path Setup:** Uncheck `Odometry` if arrows clutter the view, then click **Add → By topic → `/lawnmower_path` → Path** and set **Line Style** to `Billboards` and **Line Width** to `0.03`.

---

## 🧠 Engineering Decisions & Lessons Learned

1. **Wi-Fi SoftAP UDP (`192.168.4.1:8888`) vs. Router STA Mode:**
   Connecting the ESP32 to a standard router proved unreliable on 5 GHz networks and introduced variable DHCP leases. Hosting an onboard ESP32 SoftAP eliminated external router dependencies and delivered deterministic wireless UDP telemetry anywhere.
2. **Closed-Loop `/odom` Yaw Turns vs. Timed Open-Loop Turns:**
   Early tests using fixed `1.10 s` turns under-rotated (~54° instead of 90°), skewing the coverage grid. Refactoring `lawnmower_node.py` to a 20 Hz proportional heading controller targeting exact `/odom` yaw deltas (`±π/2` rad, tolerance `0.04 rad`) produced parallel S-shaped lanes.
3. **ROS 2 Jazzy Nav2 Stability (`use_composition:=False` & `QT_QPA_PLATFORM=xcb`):**
   On ROS 2 Jazzy + Ubuntu 24.04, running `nav2_bringup` in default composed mode (`component_container_isolated`) can trigger a `SIGSEGV` via GraphicsMagick in `map_server`, and Wayland causes RViz2 pan/zoom glitches. Running `bringup_launch.py` with `use_composition:=False` and launching RViz2 with `QT_QPA_PLATFORM=xcb` keeps every Nav2 server isolated and RViz2 responsive.
4. **5 V → 3.33 V Logic Protection on HC-SR04 `ECHO`:**
   Because ESP32 GPIOs are strictly 3.3 V tolerant while the HC-SR04 outputs a 5 V echo pulse, a **3× 2.2 kΩ (1:2) resistive voltage divider** steps `ECHO` safely to `3.33 V` into `GPIO 19` (`INPUT_PULLDOWN`).
5. **Power-Rail Isolation & Multi-Layer Safety Interlocks:**
   Leaving the L298N `5V` screw disconnected prevents back-feeding the ESP32's USB/power-bank regulator while keeping a shared `GND` reference. Combined with `HARD_SAFE_CAP = 200`, `MIN_PWM = 115`, `MAX_PWM = 175`, `WATCHDOG_MS = 600`, and `OBSTACLE_STOP_CM = 20.0`, the drivetrain fails safe under link loss or sudden obstacles.
6. **Pragmatic Kinematics Before `ros2_control`:**
   Since budget BO motors lack quadrature encoders, the Level-1 prototype integrates commanded kinematics (`r = 0.0325 m`, `L = 0.224 m`) into `/odom`, `/tf`, and `/joint_states` to validate the entire ROS 2 → RViz2 → ESP32 stack before upgrading to encoder-backed `ros2_control`.

---

## 🗺 Roadmap

- [x] Modular URDF/Xacro description with visual/collision STL meshes & inertial properties
- [x] Gazebo Harmonic 6 m × 6 m room world (`room.sdf`), `ros_gz_bridge`, `slam_toolbox`, and AMCL + Nav2 autonomous navigation
- [x] ESP32 PlatformIO firmware (`esp32dev`) with L298N PWM, `600 ms` watchdog, and `20 cm` HC-SR04 brake
- [x] Wireless Wi-Fi AP UDP ROS 2 bridge (`/cmd_vel`, `/odom`, `/tf`, `/joint_states`, `/ultrasonic`)
- [x] Closed-loop `/odom` S-pattern coverage node (`lawnmower`) with `/lawnmower_path` RViz2 visualization
- [ ] Upgrade drivetrain to quadrature-encoder DC motors + `ros2_control` (`diff_drive_controller`)
- [ ] Add onboard 2D LiDAR / monocular camera stream for real-world SLAM & Nav2 waypoint following
- [ ] Migrate onboard compute from laptop host to Raspberry Pi 4 / Jetson Orin Nano

---

## 👤 Author

**Pratyush Jain** — Robotics & ROS 2 Developer  
GitHub: [@Pratyush061](https://github.com/Pratyush061)
