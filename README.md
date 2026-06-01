# Six Joint Bot — 6-DOF Robotic Arm ROS 2 Project

A **ROS 2 Humble** based control system for a custom **6-axis robotic arm**, designed in SolidWorks and driven by serial-bus servo motors. This project provides the full stack: URDF robot description, MoveIt 2 motion planning, a custom hardware interface for real-time servo communication, and an interactive control node with multiple operating modes.

> ⚠️ **Note:** Some file names and comments contain Chinese. The URDF was auto-generated from SolidWorks via the [SW URDF Exporter](http://wiki.ros.org/sw_urdf_exporter).

---

## 📁 Project Structure

```
six_joint_bot/
├── arm_control/                  # Interactive control package (MoveIt-based)
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── src/
│       ├── main.cpp              # Entry point — creates ROS node & launches ArmControl
│       └── receiver.cpp          # Emergency-stop listener node (WIP)
│
├── arm_hardware/                 # ros2_control hardware interface
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── arm_hardware_interface.xml
│   ├── include/arm_hardware/
│   │   ├── Serial.h              # Serial protocol driver (full implementation in header)
│   │   └── arm_hardware_interface.hpp  # Hardware interface class declaration
│   └── src/
│       └── arm_hardware_interface.cpp  # Read/write cycle for 6 joints
│
├── robotic_arm_1/                # Robot description package
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── LICENSE                   # Apache 2.0
│   ├── urdf/
│   │   ├── robotic_arm_1.0.SLDASM.urdf   # Generated URDF (6 links, 6 joints)
│   │   └── robotic_arm_1.0.SLDASM.csv    # SolidWorks export metadata
│   ├── meshes/                   # STL mesh files for each link
│   │   ├── base_link.STL
│   │   ├── l1.STL ... l6.STL
│   ├── config/
│   │   ├── robotic_arm_1.rviz              # RViz2 configuration
│   │   └── joint_names_robotic arm 1.0.SLDASM.yaml
│   └── launch/
│       ├── robotic_arm_1.launch.py          # Visualisation launch (RViz + joint_state_publisher_gui)
│       └── launch_moveit2.launch.py         # MoveIt move_group launch
│
└── robotic_arm_1_moveit_config/  # MoveIt 2 configuration (auto-generated)
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/
    │   ├── robotic_arm_1.srdf              # Semantic description (arm group, home poses, collision matrix)
    │   ├── robotic_arm_1.urdf.xacro         # Main xacro (includes URDF + ros2_control)
    │   ├── robotic_arm_1.ros2_control.xacro  # ros2_control plugin config with motor IDs
    │   ├── kinematics.yaml
    │   ├── joint_limits.yaml
    │   ├── ompl_planning.yaml               # OMPL planner configs (RRTConnect default)
    │   ├── moveit_controllers.yaml
    │   ├── ros2_controllers.yaml
    │   ├── pilz_cartesian_limits.yaml
    │   └── initial_positions.yaml
    └── launch/
        ├── demo.launch.py                   # Full demo (MoveGroup + RViz + ros2_control)
        ├── move_group.launch.py
        ├── rsp.launch.py
        └── ...
```

---

## 🦾 Robot Specifications

| Property        | Value                    |
|-----------------|--------------------------|
| Degrees of freedom | 6 (all revolute)        |
| Joint names     | `j1` – `j6`              |
| Joint limits    | ±3.14 rad (±180°) typical, some restricted |
| Actuators       | Serial-bus servo motors (Dynamixel-like protocol) |
| Communication   | Serial (UART, default `/dev/ttyUSB0` @ 115200 bps) |
| IK Solver       | KDL (MoveIt kinematics plugin) |
| Default Planner | RRTConnect                |

---

## 🔌 Hardware Communication Protocol

The `arm_hardware` package implements a binary framing protocol over serial:

| Command    | Description                |
|------------|----------------------------|
| `PING id`  | Test device connectivity   |
| `MOVE id position speed` | Move joint to target (0–4095 ticks) |
| `READPOS id` | Read current position     |
| `READNAME` | Read device name           |
| `RENAME old new` | Change device ID       |

Frame format: `0xFF 0xFF <command>\n`

Tick-to-radian conversion: `0–4095` maps to `-π` to `+π`.

---

## 🎮 Control Modes

The `arm_control` package provides an interactive CLI with four modes:

1. **Position + Euler-angle mode** — Enter a target `(x, y, z, roll, pitch, yaw)`.
2. **Incremental (WASD-style) mode** — Step through **Simple** (single-axis movements) or **Expert** (custom step sizes per axis) sub-modes, moving relative to the current pose.
3. **Gripper control** — (Placeholder / WIP)
4. **Show current pose** — Prints the current end-effector position (quaternion + Euler angles).

---

## 🚀 Getting Started

### Prerequisites

- **Ubuntu 22.04** (recommended) with **ROS 2 Humble**
- MoveIt 2 (`ros-humble-moveit`)
- ros2_control (`ros-humble-ros2-control` and `ros-humble-ros2-controllers`)
- RViz 2 (`ros-humble-rviz2`)
- A C++17 compiler and CMake ≥ 3.8

### Install Dependencies

```bash
sudo apt update
sudo apt install ros-humble-moveit ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-joint-state-publisher-gui \
  ros-humble-xacro ros-humble-rviz2
```

### Build

```bash
cd ~/ros2_ws/src
git clone <this-repo-url> six_joint_bot
cd ~/ros2_ws
colcon build --packages-select arm_control arm_hardware robotic_arm_1 robotic_arm_1_moveit_config
source install/setup.bash
```

### Run

**Visualisation only** (no hardware, move joints with sliders):
```bash
ros2 launch robotic_arm_1 robotic_arm_1.launch.py
```

**MoveIt 2 full demo** (with simulated `FakeSystem` hardware):
```bash
ros2 launch robotic_arm_1_moveit_config demo.launch.py
```

**Interactive control** (requires MoveIt move_group running):
```bash
# Terminal 1 — start move_group + RViz
ros2 launch robotic_arm_1 launch_moveit2.launch.py

# Terminal 2 — run the interactive controller
ros2 run arm_control main
```

**With real hardware** — change `mock_components/GenericSystem` to `arm_hardware/ArmHardwareInterface` in `robotic_arm_1_moveit_config/config/robotic_arm_1.ros2_control.xacro` (already set by default), connect your serial servo bus to `/dev/ttyUSB0`, and ensure the motor IDs match those in the xacro file.

---

## 📜 License

This project is licensed under the **Apache License 2.0**. See [robotic_arm_1/LICENSE](robotic_arm_1/LICENSE) for the full text.

The MoveIt config package (`robotic_arm_1_moveit_config`) is under the **BSD** license (as generated by the MoveIt Setup Assistant).

---

## 👤 Maintainer

- **GR** — [3206973853@qq.com](mailto:3206973853@qq.com)

---

## ⚠️ Known Limitations / TODO

- Emergency-stop (`receiver.cpp`) is a stub — not yet implemented.
- Gripper control (`hand_catch()`) is a placeholder.
- `Serial::ReadPos` uses synchronous blocking reads with retries — may need async rework for high-frequency control loops.
- Some comments and user-facing strings are in Chinese.
