# Robocon 2026: Jetson-Teensy Navigation Stack (`robocon_nav`)

This repository contains the core ROS 2 navigation and control stack for the Robocon 2026 robot. The architecture uses a strict "Brain-Muscle" split, separating high-level autonomous strategy (Jetson) from real-time hardware execution and kinematics (Teensy via micro-ROS).

**Maintainer:** Muhammad Wafdan Taqiyya (Universitas Gadjah Mada)

---

## 🏗️ Architecture Overview

The system is divided into three distinct layers to ensure modularity, ease of tuning, and safe execution:

1. **The Co-Pilot (`strategy_copilot`)**: Holds the autonomous mission plan. It commands the Driver to move to relative waypoints and triggers hardware states (like pneumatics) upon arrival.
2. **The Driver (`pid_driver`)**: The mathematical core. It subscribes to relative movement requests, calculates spatial errors, runs a multi-axis PID loop, and publishes smooth velocity commands (`/cmd_vel`).
3. **The Muscles (Teensy Firmware)**: Runs low-level motor PID, mecanum kinematics, and sensor fusion (Encoders + IMU). It acts as a standard ROS 2 node via micro-ROS, strictly listening to `/cmd_vel` and publishing `/odom`.

```text
[Mission Logic] ---> /cmd_relative_move ---> [Relative PID] ---> /cmd_vel ---> [Teensy]
(Co-Pilot)                                   (Driver)                          (Hardware)
     ^                                          |                                 |
     |------------------ /goal_reached <--------|                                 |
     |                                                                            v
     |------------------------------------- /odom <-------------------------------|
```

---

## 📂 Package Structure

```text
robocon_nav/
├── package.xml
├── setup.py
├── robocon_nav/
│   ├── jetson_navigator.py      # The Co-Pilot (State Machine & Waypoints)
│   ├── relative_pid_node.py     # The Driver (Trajectory & Velocity PID)
│   └── mock_teensy.py           # The SITL Physics Simulator
└── teensy_firmware/             # (Reference) PlatformIO/Arduino code for Teensy
    └── main.cpp 
```

---

## 🛠️ Prerequisites & Setup

* **OS:** Ubuntu 22.04 (Native or via Distrobox) / Ubuntu 24.04
* **ROS 2:** Humble Hawksbill or Jazzy Jalisco
* **Micro-ROS:** Configured for serial communication (`/dev/ttyACM0`)

### Building the Workspace

```bash
cd ~/ros2_ws
colcon build --packages-select robocon_nav
source install/setup.bash
```

---

## 🚀 Running the Stack

### Mode 1: Software-in-the-Loop (SITL) Simulation

Test your mission logic on your laptop without the physical robot. The `mock_teensy` node will simulate the mecanum kinematics and publish fake odometry.

Open three separate terminals (ensure you `source install/setup.bash` in each):

1. **Start the Fake Hardware:**

   ```bash
   ros2 run robocon_nav mock_teensy
   ```

2. **Start the PID Driver:**

   ```bash
   ros2 run robocon_nav pid_driver
   ```

3. **Launch the Mission (Co-Pilot):**

   ```bash
   ros2 run robocon_nav strategy_copilot
   ```

### Mode 2: Live Hardware Deployment

Deploying to the physical Jetson and Teensy.

1. **Start the micro-ROS Agent:**

   ```bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
   ```

   *(Wait for the Teensy LED to turn Green, indicating a successful connection).*
2. **Start the PID Driver:**

   ```bash
   ros2 run robocon_nav pid_driver
   ```

3. **Launch the Mission:**

   ```bash
   ros2 run robocon_nav strategy_copilot
   ```

---

## ⚙️ Topics & Communication

| Topic | Type | Publisher | Subscriber | Description |
| :--- | :--- | :--- | :--- | :--- |
| `/odom` | `nav_msgs/Odometry` | Teensy / Mock | `pid_driver`, `copilot` | Fused absolute position & heading. |
| `/cmd_vel` | `geometry_msgs/Twist` | `pid_driver` | Teensy / Mock | Target linear ($X,Y$) and angular ($Z$) velocities. |
| `/cmd_relative_move`| `geometry_msgs/Pose2D`| `copilot` | `pid_driver` | Relative movement requests from current position. |
| `/goal_reached` | `std_msgs/Bool` | `pid_driver` | `copilot` | Handshake signal when a relative move completes. |
| `/fsm_command` | `std_msgs/Int32` | `copilot` | Teensy | Hardware triggers (e.g., 10=Grip, 99=ESTOP). |

---

## 🔧 Tuning the PID

If the robot overshoots or oscillates, adjust the $K_p$ gains inside `relative_pid_node.py`:

* `self.Kp_pos`: Adjusts the aggressiveness of translational movements (Forward/Strafe).
* `self.Kp_ang`: Adjusts the aggressiveness of rotational movements (Yaw).
* `self.max_speed`: Software safety limit for linear speed (m/s).

```

This acts as a solid foundation. As you add camera integrations (like a `/vision_target` topic) or external packages, you can easily append them to the architecture section!
