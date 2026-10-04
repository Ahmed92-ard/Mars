# MARS: Autonomous Mobile Manipulator System

> A complete ROS 2 workspace repository for the **MARS** autonomous mobile manipulator — featuring differential drive BLDC hub motors, Arduino motor control firmware, custom C++ `ros2_control` hardware interface, 2D LiDAR SLAM & AMCL navigation, Gazebo warehouse simulation, and integrated MoveIt 2 motion planning for an onboard 5-DOF SO-101 robotic arm.

---

## 1. System Overview

**MARS** is a combined autonomous mobile robot (AMR) and mobile manipulator platform designed for warehouse logistics, autonomous navigation, and object manipulation. The system integrates a custom differential-drive mobile chassis driven by 24V BLDC hub motors with an onboard 5-DOF SO-101 robotic arm.

The repository is structured as a self-contained multi-package ROS 2 project containing the primary robot description and navigation package (`mars`), the hardware interface plugin (`diffdrive_arduino`), and the micro-controller firmware (`firmware/motor_control`).

---

## 2. System Architecture & Hardware Specs

### Physical Hardware Architecture
- **Drive System**: 24V BLDC Hub Motors with integrated wheel encoders (46 counts per revolution).
- **Motor Controller**: Arduino microcontroller running custom PID velocity control firmware (`motor_control.ino`) at 115200 baud over serial (`/dev/ttyACM0`).
- **Hardware Interface**: Custom ROS 2 C++ `ros2_control` system hardware plugin (`diffdrive_arduino/DiffDriveArduinoHardware`).
- **Primary Perception**: RPLIDAR A1M8 2D Laser Scanner mounted at front chassis over serial (`/dev/ttyUSB0`).
- **Manipulator Arm**: Onboard 5-DOF SO-101 arm (shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll, gripper).
- **Wheel Odometry**: Direct differential drive kinematics computed by `ros2_control` (`diff_drive_controller`).

### System Block Diagram

```mermaid
graph TD
    subgraph Hardware Layer
        Arduino[Arduino Microcontroller motor_control.ino] <-->|Serial 115200 baud /dev/ttyACM0| DiffDrivePlugin[DiffDriveArduinoHardware Plugin]
        LiDAR[RPLIDAR A1M8 /dev/ttyUSB0] -->|/scan| Nav2Stack
    end

    subgraph ROS 2 Control & Navigation
        DiffDrivePlugin <-->|Encoder & PWM Commands| ControllerMgr[ros2_control Controller Manager]
        ControllerMgr -->|/odom, /joint_states| RSP[Robot State Publisher]
        RSP -->|/tf, /tf_static| Nav2Stack[Nav2 AMCL & Costmaps]
        Nav2Stack -->|/cmd_vel_nav| TwistMux[twist_mux]
        Joystick[Joy Teleop Node] -->|/cmd_vel_joy| TwistMux
        TwistMux -->|/diff_cont/cmd_vel_unstamped| ControllerMgr
    end

    subgraph Manipulation Layer
        MoveIt2[MoveIt 2 move_group] -->|FollowJointTrajectory| ControllerMgr
    end
```

---

## 3. Package Structure

```
mars/
├── README.md                           # Master repository documentation
├── LICENSE                             # MIT License
├── .gitignore                          # Git build artifact exclusions
├── mars/                               # Primary MARS ROS 2 Package
│   ├── package.xml
│   ├── CMakeLists.txt
│   ├── config/                         # Controller, Nav2, MoveIt, RViz configs
│   │   ├── my_controllers.yaml         # ros2_control controller parameters
│   │   ├── nav2_params.yaml            # Nav2 costmaps and planner configuration
│   │   ├── twist_mux.yaml              # Velocity command multiplexer settings
│   │   ├── gz_bridge.yaml              # ROS-Gazebo transport bridge topic mappings
│   │   ├── mars_config.rviz            # Pre-configured RViz display layout
│   │   └── moveit/                     # MoveIt 2 SRDF, kinematics, joint limits
│   ├── description/                    # URDF / Xacro robot models
│   │   ├── robot.urdf.xacro            # Master robot description entry point
│   │   ├── robot_core.xacro            # Mobile base geometry & inertias
│   │   ├── ros2_control.xacro          # ros2_control hardware & sim tags
│   │   ├── gazebo_control.xacro        # Gazebo simulation plugin configuration
│   │   ├── lidar.xacro                 # 2D LiDAR link & Gazebo sensor
│   │   ├── so101_arm.urdf.xacro        # SO-101 5-DOF arm manipulator model
│   │   └── so101_arm_common.xacro     # Shared mesh visuals & joint limits
│   ├── launch/                         # ROS 2 Python launch scripts
│   │   ├── launch_sim.launch.py        # Full Gazebo warehouse simulation stack
│   │   ├── launch_robot.launch.py      # Physical hardware bringup stack
│   │   ├── warehouse_moveit.launch.py  # Standalone MoveIt 2 warehouse simulation
│   │   ├── navigation_launch.py        # Nav2 navigation stack bringup
│   │   ├── rsp.launch.py               # Robot state publisher bringup
│   │   └── joystick.launch.py          # Teleop gamepad node bringup
│   ├── maps/                           # Occupancy grid maps (.yaml + .pgm)
│   │   ├── warehouse.yaml / .pgm       # Warehouse environment map
│   │   ├── classroom.yaml / .pgm       # Classroom environment map
│   │   └── lab.yaml                    # Lab map description
│   ├── worlds/                         # Gazebo world files
│   │   └── warehouse_so101.world.sdf   # Gazebo Sim warehouse world
│   └── scripts/                        # Helper scripts
├── diffdrive_arduino/                  # ROS 2 C++ Hardware Interface Package
│   ├── package.xml
│   ├── CMakeLists.txt
│   ├── diffdrive_arduino.xml           # Pluginlib plugin export manifest
│   ├── hardware/                       # DiffDriveArduinoHardware C++ implementation
│   ├── bringup/                        # Standalone hardware bringup launch scripts
│   └── description/                    # Hardware verification URDF models
└── firmware/                           # Microcontroller Firmware
    └── motor_control/
        └── motor_control.ino           # Arduino PID motor control & encoder feedback
```

---

## 4. Key ROS 2 Nodes & Interfaces

| Component / Node | ROS Package | Responsibilities |
| :--- | :--- | :--- |
| `robot_state_publisher` | `robot_state_publisher` | Broadcasts `/tf` and `/tf_static` coordinate transforms from URDF |
| `ros2_control_node` | `controller_manager` | Manages `diff_cont`, `joint_broad`, `arm_controller`, and `gripper_controller` |
| `DiffDriveArduinoHardware` | `diffdrive_arduino` | Communicates over serial with Arduino for wheel velocities and encoder ticks |
| `map_server` | `nav2_map_server` | Loads 2D occupancy grid maps (`maps/warehouse.yaml`) |
| `amcl` | `nav2_amcl` | Adaptive Monte Carlo 2D LiDAR localization against static map |
| `planner_server` / `controller_server` | `nav2_planner` / `nav2_dwb_controller` | Global path planning (NavFn) & local obstacle avoidance (DWB) |
| `twist_mux` | `twist_mux` | Multiplexes joystick (`/cmd_vel_joy`) and navigation (`/cmd_vel_nav`) velocity commands |
| `move_group` | `moveit_ros_move_group` | Kinematics, trajectory planning, and collision checking for SO-101 arm |

### Key Topics & Commands

| Topic / Service | Message Type | Description |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR scan data from RPLIDAR A1M8 or Gazebo ray sensor |
| `/diff_cont/odom` | `nav_msgs/msg/Odometry` | Differential drive wheel odometry |
| `/cmd_vel_out` | `geometry_msgs/msg/Twist` | Final velocity command to motor controllers |
| `/joint_states` | `sensor_msgs/msg/JointState` | Current positions and velocities of wheel joints and arm joints |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Action interface for SO-101 arm motion execution |

---

## 5. Arduino Firmware (`firmware/motor_control/motor_control.ino`)

The micro-controller firmware runs on an Arduino connected to 24V BLDC motor drivers and optical wheel encoders.

- **Serial Protocol**: Communicates at `115200` baud rate over USB serial (`/dev/ttyACM0`).
- **Motor Commands**: Receives target tick velocities: `m <left_target> <right_target>`.
- **Encoder Feedback**: Transmits current encoder ticks: `<left_ticks> <right_ticks>`.
- **PID Control Loop**: Computes proportional-integral-derivative velocity adjustment at 30 Hz (`PID_RATE 30`).
- **PID Tuning Command**: Accepts dynamic PID parameter updates: `u <kp>:<kd>:<ki>:<ko>`.

---

## 6. Hardware vs. Simulation Modes

| Feature | Simulation Mode (`sim_mode:=true`) | Physical Hardware Mode (`sim_mode:=false`) |
| :--- | :--- | :--- |
| **Physics / World** | Gazebo Sim (`warehouse_so101.world.sdf`) | Physical warehouse environment |
| **Hardware Plugin** | `gz_ros2_control/GazeboSimSystem` | `diffdrive_arduino/DiffDriveArduinoHardware` |
| **Serial Port** | N/A | `/dev/ttyACM0` (115200 baud) |
| **LiDAR Input** | Gazebo Ray Sensor (`/scan`) | RPLIDAR A1M8 over `/dev/ttyUSB0` |
| **Clock Source** | Simulated time (`use_sim_time:=true`) | System clock (`use_sim_time:=false`) |

---

## 7. Build & Setup Instructions

### Prerequisites
- **ROS 2**: Jazzy Jalisco or Humble Hawksbill.
- **Dependencies**:
  ```bash
  sudo apt update
  sudo apt install -y \
    ros-$ROS_DISTRO-ros2-control \
    ros-$ROS_DISTRO-ros2-controllers \
    ros-$ROS_DISTRO-nav2-bringup \
    ros-$ROS_DISTRO-nav2-amcl \
    ros-$ROS_DISTRO-moveit \
    ros-$ROS_DISTRO-twist-mux \
    ros-$ROS_DISTRO-ros-gz \
    ros-$ROS_DISTRO-xacro
  ```

### Building the Workspace
Link the repository packages into your ROS 2 workspace:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Link packages
ln -s /home/ahmed/Desktop/Projects/mars/mars .
ln -s /home/ahmed/Desktop/Projects/mars/diffdrive_arduino .

# Build
cd ~/ros2_ws
colcon build

# Source workspace
source install/setup.bash
```

---

## 8. Running Simulation & Hardware

### A. Full Gazebo Warehouse Simulation
Launches Gazebo warehouse world, MARS rover model, ros2_control spawners, Nav2 map server/AMCL, MoveIt 2, and RViz2:

```bash
ros2 launch mars launch_sim.launch.py
```

### B. MoveIt 2 Warehouse Arm Simulation
```bash
ros2 launch mars warehouse_moveit.launch.py
```

### C. Physical Hardware Deployment
To deploy on the physical robot (with Arduino on `/dev/ttyACM0` and RPLIDAR A1M8 on `/dev/ttyUSB0`):

```bash
ros2 launch mars launch_robot.launch.py
```

### D. Manual Keyboard Teleoperation
To drive the differential drive base using keyboard controls:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/diff_cont/cmd_vel_unstamped
```

---

## 9. License

This project is licensed under the [MIT License](LICENSE).
