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
[Architecture](#-system-architecture) •
[Hardware & Wiring](#-hardware--electrical-architecture) •
[Simulation & Nav2](#-simulation-gazebo-harmonic--nav2) •
[Hardware Bringup](#-hardware-bringup-wi-fi-udp--usb) •
[Engineering Decisions](#-engineering-decisions--lessons-learned) •
[Roadmap](#-roadmap)

</div>

---

## 🚀 Overview

`ros2-tb3-waffle-rover` is a modular, full-stack mobile robotics platform engineered to bridge **physics simulation** and **low-cost embedded hardware** using a unified ROS 2 Jazzy interface.

The same high-level ROS 2 control interfaces (`/cmd_vel`, `/odom`, `/tf`, `/joint_states`) drive both:
1. **Digital Twin Simulation** — A custom TurtleBot3 Waffle-inspired URDF/Xacro model with STL meshes running in **Gazebo Harmonic**, integrated with **`slam_toolbox`** and a tuned **Nav2** navigation stack inside a walled 6 m × 6 m test environment.
2. **Physical 2WD Hardware Rover** — A custom-built differential-drive rover powered by an **ESP32 DevKit V1**, **L298N H-Bridge**, **100 RPM BO geared motors**, and an **HC-SR04 ultrasonic sensor**, communicating wirelessly with ROS 2 over an onboard **ESP32 Wi-Fi SoftAP UDP bridge** (`192.168.4.1:8888`) or tethered USB serial.

### Key Highlights
- **Zero-Router Wireless Telemetry (`wifi_bridge`):** Low-latency UDP control from an Ubuntu ROS 2 host directly to the ESP32 SoftAP, streaming velocity commands and publishing `/odom`, `/tf`, `/joint_states`, and `/ultrasonic` for live RViz2 visualization.
- **Closed-Loop S-Pattern Coverage (`lawnmower_node`):** Autonomous boustrophedon (lawnmower) trajectory generator using closed-loop `/odom` yaw targets (`π/2` rad turns) and live `/lawnmower_path` (`nav_msgs/msg/Path`) rendering in RViz2.
- **Embedded Safety Stack:** Firmware-level `600 ms` communication watchdog, PWM hard safety cap (`200/255`), `20.0 cm` HC-SR04 emergency braking, and a 3× 2.2 kΩ voltage divider protecting the ESP32's 3.3 V GPIO.
- **Clean Workspace Separation:** PlatformIO embedded firmware lives cleanly alongside ROS 2 packages with `COLCON_IGNORE` so `colcon build` stays fast and error-free.

---

## 🏗 System Architecture

```mermaid
flowchart LR
    subgraph ROS2["Ubuntu Host — ROS 2 Jazzy"]
        A["Teleop / Nav2 / lawnmower_node"] -->|"/cmd_vel (Twist)"| B{"Transport Bridge"}
        B -->|"Sim Mode"| GZ["ros_gz_bridge + Gazebo Harmonic"]
        B -->|"Hardware Wi-Fi"| W["wifi_bridge (UDP 8888)"]
        B -->|"Hardware USB"| S["serial_bridge (115200 baud)"]
        W -->|"/odom, /tf, /joint_states, /ultrasonic"| RV["RViz2 & Path Viz"]
        GZ -->|"/scan, /odom, /tf"| SLAM["slam_toolbox + Nav2"]
    end

    subgraph HW["Physical 2WD Rover — ESP32 DevKit V1"]
        W <-->|"Wi-Fi SoftAP (192.168.4.1)"| MCU["ESP32 C++ Firmware\n(Watchdog + Kinematics)"]
        S <-->|"UART"| MCU
        MCU -->|"PWM + Dir (6 GPIO)"| L298["L298N Dual H-Bridge"]
        L298 -->|"OUT1-4"| MOT["2× 100 RPM BO Motors\n(65 mm Wheels)"]
        US["HC-SR04 Ultrasonic"] -->|"3× 2.2kΩ Divider (3.33V)"| MCU
    end
```

### ROS 2 Interface Summary

| Topic / Frame | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Host → Rover/Sim | Linear (`vx`) and angular (`wz`) velocity commands |
| `/odom` | `nav_msgs/msg/Odometry` | Rover/Sim → Host | Differential-drive pose and twist estimate |
| `/tf` | `tf2_msgs/msg/TFMessage` | Rover/Sim → Host | `odom → base_footprint` transform tree |
| `/joint_states` | `sensor_msgs/msg/JointState` | Rover/Sim → Host | Left/right wheel rotation states for RViz2 visualization |
| `/ultrasonic` | `sensor_msgs/msg/Range` / `Float32` | ESP32 → Host | Front obstacle distance measurement (cm / m) |
| `/lawnmower_path` | `nav_msgs/msg/Path` | `lawnmower_node` → RViz2 | Real-time S-pattern trajectory trail |

---

## 📁 Repository Structure

```text
ros2-tb3-waffle-rover/
├── docs/
│   └── images/
│       ├── banner.svg                        # Project header banner
│       ├── wiring_schematic.svg              # Electrical & GPIO architecture diagram
│       └── chassis_blueprint.svg             # 300×236 mm mechanical & CoM layout
├── firmware/
│   ├── COLCON_IGNORE                         # Isolates PlatformIO firmware from colcon
│   └── tb3_esp32_driver/                     # PlatformIO C++ project (esp32doit-devkit-v1)
│       ├── platformio.ini
│       └── src/main.cpp                      # Wi-Fi AP UDP driver, PWM, watchdog, HC-SR04
├── tb3_waffle_serial_bridge/                 # ROS 2 Jazzy ament_python hardware bridge
│   ├── config/
│   │   ├── wifi_bridge.yaml                  # UDP endpoint (192.168.4.1:8888) & kinematics
│   │   └── serial_bridge.yaml                # USB serial fallback parameters
│   ├── launch/
│   │   ├── wifi_robot_bringup.launch.xml     # Wireless rover + robot_state_publisher + RViz2
│   │   └── real_robot_bringup.launch.xml     # Tethered USB serial bringup
│   └── tb3_waffle_serial_bridge/
│       ├── wifi_bridge.py                    # Bidirectional UDP ↔ ROS 2 bridge node
│       ├── serial_bridge.py                  # Bidirectional USB Serial ↔ ROS 2 bridge node
│       └── lawnmower_node.py                 # Closed-loop /odom S-pattern coverage node
└── tb3_waffle_vacuum_description/            # ROS 2 Jazzy URDF, Gazebo Harmonic & Nav2 pkg
    ├── config/
    │   ├── gz_bridge.yaml                    # ros_gz_bridge topic mappings
    │   └── nav2_params.yaml                  # Tuned Nav2 stack (radius 0.18 m, inflation 0.45 m)
    ├── docs/                                 # Inertial & BOM engineering specifications
    ├── launch/
    │   └── gazebo_sim.launch.xml             # Gazebo Harmonic + spawn + bridge launch
    ├── meshes/                               # Visual & collision STL geometry
    ├── urdf/                                 # Modular Xacro (robot, inertials, ros_gz plugins)
    └── worlds/
        └── room.sdf                          # 6 m × 6 m walled room with static obstacles
```

---

## ⚡ Hardware & Electrical Architecture

![Hardware Electrical Architecture](docs/images/wiring_schematic.svg)

### ESP32 DevKit V1 Pinout

| Subsystem | Signal | ESP32 GPIO | Destination / Notes |
| :--- | :--- | :---: | :--- |
| **Left Motor (L298N)** | `ENA` (PWM) | `GPIO 25` | Remove `ENA` jumper cap; connect front-row pin |
| **Left Motor (L298N)** | `IN1` / `IN2` | `GPIO 26` / `GPIO 27` | Direction control (`OUT1` / `OUT2`) |
| **Right Motor (L298N)** | `ENB` (PWM) | `GPIO 32` | Remove `ENB` jumper cap; connect front-row pin |
| **Right Motor (L298N)** | `IN3` / `IN4` | `GPIO 14` / `GPIO 13` | Direction control (`OUT3` / `OUT4`) |
| **Ultrasonic (HC-SR04)** | `TRIG` | `GPIO 18` | Direct 3.3 V trigger output |
| **Ultrasonic (HC-SR04)** | `ECHO` | `GPIO 19` | **Via 3× 2.2 kΩ 1:2 voltage divider** (`5.0 V → 3.33 V`) |
| **Power & Ground** | `GND` | `GND` | Common ground shared with L298N `GND` & battery `(-)` |
| **Power Isolation** | `5V` | *Unconnected* | L298N `5V` screw left **empty**; ESP32 powered via USB/power bank |

### Chassis Footprint & Stability Design

![Chassis Blueprint](docs/images/chassis_blueprint.svg)

### Hardware Bill of Materials (Level-1 Prototype)

| Component | Specification | Qty | Purpose |
| :--- | :--- | :---: | :--- |
| **ESP32 DevKit V1** | 30-pin Dual-Core Wi-Fi MCU | 1 | Wireless UDP comms, PWM motor control, HC-SR04 safety |
| **L298N Motor Driver** | Dual H-Bridge (2 A/ch) | 1 | Differential-drive motor power stage |
| **BO Geared Motors** | Single-shaft, 100 RPM | 2 | Left & right drive actuators |
| **Robot Wheels** | 65 mm diameter (`r = 0.0325 m`) | 2 | Primary drive wheels (`224 mm` track) |
| **Front Ball Caster** | Low-friction omnidirectional | 1 | 3-point static stability support |
| **HC-SR04 Sensor** | 2–400 cm ultrasonic rangefinder | 1 | Forward obstacle detection & `20 cm` auto-brake |
| **18650 Li-Ion Cells + Holder** | 2S (7.4 V–8.4 V) + SPST Rocker Switch | 1 set | Isolated motor power rail with physical kill switch |
| **400-pt Breadboard + 2.2 kΩ Resistors** | Solderless prototyping + 1:2 divider | 1 set | Logic-level shifting (`5 V → 3.33 V`) & signal routing |

---

## 💻 Simulation (Gazebo Harmonic + SLAM + Nav2)

### Prerequisites
Install the required ROS 2 Jazzy packages on Ubuntu 24.04:
```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-tf2-tools \
  python3-serial
```

### Build the Workspace
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Pratyush061/ros2-tb3-waffle-rover.git tb3_waffle_vacuum
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Launch Gazebo Harmonic Simulation
```bash
ros2 launch tb3_waffle_vacuum_description gazebo_sim.launch.xml
```
In separate terminals, launch SLAM and Nav2 with the repository's tuned parameters (`base_footprint`, `robot_radius: 0.18`, `inflation_radius: 0.45`, `enable_stamped_cmd_vel: false`):
```bash
# Terminal 2 — SLAM Toolbox
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true

# Terminal 3 — Nav2 Navigation Stack
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=$(ros2 pkg prefix tb3_waffle_vacuum_description)/share/tb3_waffle_vacuum_description/config/nav2_params.yaml
```

---

## 📡 Hardware Bringup (Wi-Fi UDP & USB)

### 1. Flash ESP32 Firmware
Open `firmware/tb3_esp32_driver/` in its own VS Code window with **PlatformIO** and upload (`upload_speed = 115200`).
> **Note:** Unplug the HC-SR04 `VCC` lead from `VIN` while flashing to avoid brownout/stub-flasher timeouts.

### 2. Wireless Wi-Fi AP Bringup (Recommended)
1. Power the rover (flip the rocker switch ON) and connect your Ubuntu laptop to the ESP32 Wi-Fi Access Point (`192.168.4.1`).
2. Verify connectivity:
   ```bash
   ping -c 3 192.168.4.1
   ```
3. Launch the wireless bridge and RViz2 model:
   ```bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch tb3_waffle_serial_bridge wifi_robot_bringup.launch.xml
   ```
   *(For tethered USB testing, use `ros2 launch tb3_waffle_serial_bridge real_robot_bringup.launch.xml` instead.)*

### 3. Drive or Run Autonomous Coverage
- **Manual Keyboard Teleop:**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
- **Autonomous S-Pattern Coverage (`lawnmower_node`):**
  ```bash
  ros2 run tb3_waffle_serial_bridge lawnmower_node
  ```
  - **Emergency Stop:** Press `Ctrl+C` in the terminal (the node publishes zero-velocity on shutdown, and the ESP32 `600 ms` watchdog halts motors automatically if packets stop).
  - **RViz2 Path Visualization:** Click **Add → By topic → `/lawnmower_path` → Path**, then set **Line Style** to `Billboards` and **Line Width** to `0.03` for a crisp S-shaped trajectory line.

---

## 🧠 Engineering Decisions & Lessons Learned

This repository captures real sim-to-real engineering trade-offs resolved during hardware integration:

1. **Wi-Fi SoftAP UDP vs. Router STA Mode:**
   Connecting the ESP32 to a home router proved brittle on dual-band 5 GHz networks and introduced variable DHCP IPs. Switching the ESP32 to an onboard **SoftAP (`192.168.4.1:8888`)** eliminated external network dependencies and gave deterministic sub-20 ms UDP control anywhere.
2. **Closed-Loop `/odom` Yaw Turns vs. Timed Open-Loop Turns:**
   Initial coverage tests used fixed `1.10 s` turn durations, which under-rotated (~54° instead of 90°) and skewed the coverage grid. Refactoring `lawnmower_node.py` to track integrated `/odom` yaw targets (`±π/2` rad) produced parallel, repeatable S-shaped lanes.
3. **5 V → 3.33 V Logic Protection on HC-SR04 `ECHO`:**
   The ESP32's GPIOs are strictly 3.3 V tolerant while the HC-SR04 outputs a 5 V `ECHO` pulse. Rather than relying on a single series resistor, a **3× 2.2 kΩ (1:2) resistive divider** steps the signal safely to `3.33 V` on `GPIO 19`.
4. **Power-Rail Isolation & Multi-Layer Safety:**
   Leaving the L298N `5V` terminal disconnected prevents back-feeding voltage into the ESP32's USB/power-bank regulator. Combined with a `600 ms` firmware watchdog, a `200/255` PWM cap, and a `20 cm` ultrasonic brake, the rover fails safe even if the ROS 2 host disconnects mid-run.
5. **Pragmatic Kinematics Before `ros2_control`:**
   Because low-cost BO motors lack quadrature encoders, the Level-1 prototype uses software-integrated dead-reckoning odometry (`WHEEL_RADIUS = 0.0325 m`, `WHEEL_SEPARATION = 0.224 m`) to validate the full ROS 2 → RViz2 → ESP32 pipeline before upgrading to encoder-backed `ros2_control`.

---

## 🗺 Roadmap

- [x] Modular URDF/Xacro robot description with visual/collision STL meshes & inertial specs
- [x] Gazebo Harmonic room world (`room.sdf`) + `ros_gz_bridge` + `slam_toolbox` + Nav2 config
- [x] ESP32 PlatformIO firmware with L298N PWM control, `600 ms` watchdog & `20 cm` HC-SR04 brake
- [x] Wireless Wi-Fi AP UDP ROS 2 bridge (`/cmd_vel`, `/odom`, `/tf`, `/joint_states`, `/ultrasonic`)
- [x] Closed-loop `/odom` S-pattern coverage node (`lawnmower_node`) with `/lawnmower_path` RViz2 viz
- [ ] Upgrade drivetrain to quadrature-encoder DC motors + `ros2_control` (`diff_drive_controller`)
- [ ] Add onboard 2D LiDAR / monocular camera stream for real-world SLAM & Nav2 waypoint following
- [ ] Migrate onboard compute from laptop host to Raspberry Pi 4 / Jetson Orin Nano

---

## 👤 Author

**Pratyush Jain** — Robotics & ROS 2 Developer  
GitHub: [@Pratyush061](https://github.com/Pratyush061)
