# TurtleBot3 Waffle Vacuum Robot — CAD, Inertial & Real-Hardware Specification

## System Summary
- **Coordinate System:** ROS REP-103 (`+X` forward, `+Y` left, `+Z` up), STL units in **meters** (`scale="1 1 1"`)
- **Overall Envelope:** `313.9 mm (L) × 306.0 mm (W) × 166.0 mm (H)`
- **Total Robot Mass:** `3.197 kg`
- **Total Center of Mass (in `base_link`):** `(4.15, 1.77, 63.30) mm`
- **Kinematics:** Differential drive, wheel radius `0.036 m` (72 mm OD), wheel separation `0.284 m`
- **Target Stack:** ROS 2 Jazzy + Gazebo Harmonic (`ros_gz`)

## Key Engineering Upgrades Over Reference Concept
- **Motor Driver:** Replaced inefficient L298N BJT driver with **Cytron MDD10A Dual 10A MOSFET Driver** (eliminates 2–3V heat drop).
- **Sealed Vacuum Airflow:** Ducted front floor nozzle → removable 320 mL dustbin → 12-pleat HEPA filter cartridge → 12V brushless centrifugal blower scroll volute → rear exhaust diffuser.
- **Power Safety & Regulation:** Dedicated 5V/5A Buck Converter (safe for RPi 4B under ROS 2 load), 30A MOSFET vacuum switch, 20A ATC blade fuse, main rocker switch, and top-accessible Red Mushroom E-Stop.
- **Navigation & Safety Sensors:** Added **BNO085 9-DOF IMU** near CoM (for `robot_localization` EKF), **Intel RealSense D435i** front RGB-D camera (signature TB3 Waffle feature), **3× IR cliff sensors**, and a **front mechanical bump skirt**.

## Per-Link STL Inventory & Exact Computed Inertial Properties
| Link / STL Name | Joint | Mass (kg) | BBox L×W×H (mm) | Local CoM (mm) | Ixx (kg·m²) | Iyy (kg·m²) | Izz (kg·m²) | Hardware / Material |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `chassis_bottom_plate.stl` | fixed | 0.265 | 300.0×280.0×9.0 | (-4.9, 0.0, 20.1) | 1.544e-03 | 2.004e-03 | 3.548e-03 | PETG 4mm + M3 brass inserts |
| `chassis_middle_deck.stl` | fixed | 0.255 | 300.0×280.0×8.0 | (-0.0, -0.1, 74.0) | 1.561e-03 | 1.806e-03 | 3.367e-03 | PETG/Acrylic 4mm waffle plate |
| `chassis_top_plate.stl` | fixed | 0.215 | 276.0×256.0×15.0 | (1.0, -0.6, 119.2) | 1.220e-03 | 1.466e-03 | 2.683e-03 | PETG 4mm louvered sensor deck |
| `standoffs_lower.stl` | fixed | 0.085 | 231.5×238.5×56.5 | (0.0, 0.0, 46.1) | 1.051e-03 | 6.958e-04 | 1.708e-03 | 8x M3x50mm brass hex standoffs |
| `standoffs_upper.stl` | fixed | 0.065 | 219.5×226.5×48.5 | (-0.0, 0.0, 97.9) | 6.893e-04 | 4.978e-04 | 1.166e-03 | 6x M3x42mm brass hex standoffs |
| `front_bumper_cliff.stl` | fixed | 0.110 | 73.9×265.4×33.5 | (134.7, 0.0, 25.9) | 6.634e-04 | 4.801e-05 | 6.952e-04 | ABS bumper + 3x IR cliff pods |
| `wheel_left.stl` | continuous | 0.095 | 72.0×22.0×72.0 | (0.0, 0.0, -0.0) | 3.749e-05 | 6.933e-05 | 3.749e-05 | 72mm OD rubber tire + Al hub |
| `wheel_right.stl` | continuous | 0.095 | 72.0×22.0×72.0 | (0.0, 0.0, -0.0) | 3.749e-05 | 6.933e-05 | 3.749e-05 | 72mm OD rubber tire + Al hub |
| `motor_left.stl` | fixed | 0.215 | 42.0×92.5×40.5 | (0.0, 3.8, -0.6) | 9.305e-05 | 3.802e-05 | 9.472e-05 | JGB37-520 12V encoder + L-bracket |
| `motor_right.stl` | fixed | 0.215 | 42.0×92.5×40.5 | (0.0, -3.8, -0.6) | 9.305e-05 | 3.802e-05 | 9.472e-05 | JGB37-520 12V encoder + L-bracket |
| `caster_front.stl` | fixed | 0.045 | 24.0×38.0×18.0 | (0.0, -0.0, -6.5) | 2.956e-06 | 2.122e-06 | 3.425e-06 | 16mm chrome steel ball caster |
| `caster_rear.stl` | fixed | 0.045 | 24.0×38.0×18.0 | (0.0, -0.0, -6.5) | 2.956e-06 | 2.122e-06 | 3.425e-06 | 16mm chrome steel ball caster |
| `side_brush_left.stl` | continuous | 0.035 | 79.2×91.2×15.3 | (0.0, 0.0, -8.4) | 5.846e-06 | 5.846e-06 | 1.126e-05 | 3-arm nylon sweeper brush |
| `side_brush_right.stl` | continuous | 0.035 | 79.2×91.2×15.3 | (0.0, 0.0, -8.4) | 5.846e-06 | 5.846e-06 | 1.126e-05 | 3-arm nylon sweeper brush |
| `vacuum_nozzle_duct.stl` | fixed | 0.075 | 41.0×128.0×53.0 | (70.9, -0.2, 25.6) | 9.259e-05 | 2.094e-05 | 8.727e-05 | Sealed PETG suction nozzle + TPU lip |
| `dustbin_hepa_assembly.stl` | fixed | 0.165 | 92.0×112.0×48.5 | (14.5, -0.0, 45.2) | 1.736e-04 | 1.195e-04 | 2.342e-04 | 320mL bin + pleated HEPA filter |
| `vacuum_blower_turbine.stl` | fixed | 0.210 | 116.0×96.0×45.0 | (-75.7, -3.1, 44.2) | 1.026e-04 | 1.788e-04 | 2.384e-04 | 12V brushless centrifugal blower |
| `battery_3s_lipo.stl` | fixed | 0.385 | 164.5×50.0×28.4 | (-1.8, 0.0, 13.3) | 8.604e-05 | 6.518e-04 | 6.956e-04 | 3S 11.1V 5000mAh LiPo + XT60 |
| `raspberry_pi_4b.stl` | fixed | 0.078 | 87.0×56.5×20.9 | (7.1, 0.5, 8.8) | 1.769e-05 | 4.747e-05 | 5.831e-05 | RPi 4B + finned heatsink + 30mm fan |
| `motor_driver_mdd10a.stl` | fixed | 0.068 | 84.5×62.0×17.6 | (0.1, -6.3, 5.7) | 2.025e-05 | 3.396e-05 | 5.115e-05 | Cytron MDD10A 2x10A MOSFET driver |
| `esp32_microros_board.stl` | fixed | 0.032 | 56.0×38.0×13.5 | (0.3, 0.0, 5.3) | 4.035e-06 | 7.623e-06 | 1.054e-05 | ESP32-WROOM-32 micro-ROS carrier |
| `power_distribution_module.stl` | fixed | 0.115 | 68.0×58.0×56.0 | (-3.8, 2.0, 17.0) | 4.963e-05 | 5.304e-05 | 4.241e-05 | 5V/5A buck, 30A MOSFET, 20A fuse, E-Stop |
| `imu_bno085.stl` | fixed | 0.012 | 26.0×22.0×7.6 | (0.0, -1.5, 1.8) | 5.039e-07 | 6.807e-07 | 1.111e-06 | BNO085 9-DOF IMU on damping mounts |
| `lidar_rplidar_a1m8_base.stl` | fixed | 0.125 | 89.0×72.0×25.5 | (-9.6, 0.0, 8.1) | 2.878e-05 | 6.372e-05 | 7.995e-05 | Slamtec RPLiDAR A1M8 base + drive motor |
| `lidar_rplidar_a1m8_rotor.stl` | continuous | 0.065 | 71.0×70.0×22.0 | (0.3, 0.0, 11.6) | 2.143e-05 | 2.193e-05 | 3.832e-05 | RPLiDAR A1M8 rotating optical turret |
| `camera_realsense_d435i.stl` | fixed | 0.092 | 46.0×90.0×38.0 | (-0.6, 0.0, -1.7) | 5.880e-05 | 1.373e-05 | 5.874e-05 | Intel RealSense D435i + Al bracket |

## Quick Start in ROS 2 Jazzy + Gazebo Harmonic
```bash
# Extract tb3_waffle_vacuum_description into ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select tb3_waffle_vacuum_description
source install/setup.bash
# Verify xacro expansion & URDF tree:
xacro $(ros2 pkg prefix tb3_waffle_vacuum_description)/share/tb3_waffle_vacuum_description/urdf/tb3_waffle_vacuum.urdf.xacro > /tmp/tb3_waffle_vacuum.urdf
check_urdf /tmp/tb3_waffle_vacuum.urdf
```