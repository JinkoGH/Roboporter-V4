# Roboporter-V4

[![ROS 2 Lyrical](https://img.shields.io/badge/ROS2-Lyrical-blue.svg)](https://docs.ros.org/en/lyrical/index.html)
[![Build Status](https://img.shields.io/badge/build-passing-brightgreen.svg)]()
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

Welcome to the central software repository for the **Roboporter Project (2026/2027)**. This project focuses on building a modular, reliable, and safe Autonomous Mobile Robot (AMR) designed for indoor payload transport within the Mappin Building.

**Phase 1** focuses strictly on establishing the core ROS 2 software infrastructure, manual teleoperation via an 8BitDo Ultimate Gamepad, command arbitration, safety watchdogs, sensor drivers, Foxglove Studio telemetry streaming, and establishing the groundwork for a Gazebo simulation digital twin in preparation for Phase 2 (full autonomy via Nav2 and SLAM Toolbox).

--- 

## Predecessor Projects

Roboporter V4 builds upon the mechanical chassis and hardware baseline developed across three prior University of Sheffield group projects:
- **Roboporter V1 (2013–2014):** [Project Report Code](docs/predecessor%20projects/Roboporter%20report%202014%20code.pdf)
- **Roboporter V2 (2017–2018):** [GitHub Repository](https://github.com/flemish4/RoboPorter)
- **Roboporter V3 (2023–2024):** [GitHub Repository](https://github.com/chtbaldwin2/EEE481-Roboporter)

---

## Development Documents
- [System Architecture](docs/System%20Architecture.md)
- [Phase 1 Remote Control Setup](docs/Phase%201%20Remote%20Control%20Setup.md)

---

## Table of Contents
1. [Repository Directory Structure](#repository-directory-structure)
2. [Safety & Failsafe Logic](#safety--failsafe-logic)
3. [Getting Started & Installation](#getting-started--installation)
   - [Prerequisites](#prerequisites)
   - [Operator Base Station Setup](#operator-base-station-setup)
   - [Onboard Raspberry Pi 4B Setup](#onboard-raspberry-pi-4b-setup)
4. [Building & Running the System](#building--running-the-system)
5. [Gazebo Digital Twin & Phase 2 Groundwork](#gazebo-digital-twin--phase-2-groundwork)
6. [License](#license)

---

## Repository Directory Structure


```text
# Python 

Roboporter-V4/
├── config/                         # Global system parameters, Foxglove layouts, and launch configs
├── docs/                           # Architecture diagrams, task lists, and project documentation
├── firmware/                       # Embedded MCU microcode
│   └── arduino_mega_control/       # Arduino Mega 2560 R3 firmware (PID motor loops & encoder ISRs)
├── LICENSE                         # Project license
├── README.md                       # Project overview and setup instructions
├── src/                            # ROS 2 Colcon Workspace Source Directory
│   ├── roboporter_bringup/         # [PENDING - empty placeholder, no package.xml yet]
│   │   ├── launch/                 # (planned) operator_pc.launch.py, robot_onboard.launch.py
│   │   └── config/                 # (planned) subsystem parameter files (.yaml)
│   ├── roboporter_teleop/          # [ROS 2 Package - Python / ament_python]
│   │   ├── config/                 # teleop_config.yaml (gamepad axes, scales, deadman)
│   │   ├── launch/                 # teleop.launch.py (wraps upstream teleop_twist_joy)
│   │   ├── package.xml
│   │   └── setup.py
│   ├── roboporter_safety/          # [ROS 2 Package - Python / ament_python]
│   │   ├── config/                 # cmd_vel_mux.yaml (watchdog + mux parameters)
│   │   ├── launch/                 # safety.launch.py (watchdog_node + cmd_vel_mux)
│   │   ├── roboporter_safety/      # Watchdog node & cmd_vel_mux arbitration
│   │   ├── package.xml
│   │   └── setup.py
│   ├── roboporter_drivers/         # [ROS 2 Package - Python / ament_python]
│   │   ├── roboporter_drivers/     # arduino_bridge_node.py (USB serial bridge)
│   │   ├── package.xml
│   │   └── setup.py
│   ├── roboporter_description/     # [PENDING - empty placeholder, no URDF yet]
│   │   ├── urdf/                   # (planned) Roboporter Xacro / URDF kinematic models
│   │   └── meshes/                 # (planned) visual and collision STL/DAE geometries
│   ├── roboporter_gazebo/          # [PENDING - empty placeholder, no simulation yet]
│   │   ├── worlds/                 # (planned) Mappin building 3D simulation worlds
│   │   └── launch/                 # (planned) Gazebo digital twin spawn scripts
│   └── roboporter_navigation/      # [PENDING - empty placeholder, Phase 2 target]
│       ├── config/                 # (planned) Nav2 planner/controller costmap parameters
│       ├── maps/                   # (planned) saved 2D occupancy grid maps
│       └── src/                    # (planned) custom BehaviorTree.CPP leaf nodes & plugins
└── tools/                         # Cross-platform developer & host utilities (non-Colcon)
    └── wsl_gamepad_bridge/         # Windows 11 + WSL2 XInput-to-ROS 2 /joy bridge
        ├── win_joy_sender.py       # Runs on Windows PowerShell (polls XInput -> UDP :5005)
        └── wsl_joy_bridge.py       # Runs in Ubuntu WSL2 (UDP :5005 -> /joy topic)
```

---

## Safety & Failsafe Logic

Safety is enforced via a two-tier safety system combining a physical hardware cut-off with automatic software safety watchdogs.

### 1. Hardware Emergency Stop
A physical emergency stop button wired into the 12V supply path hard-cuts power directly to the Mtronics ESC motor controllers, bringing the chassis to an immediate physical halt while retaining power to the Raspberry Pi to preserve log data.

### 2. Software Watchdog (`watchdog_node`)
The `watchdog_node` runs as a high-priority supervisor process on the Raspberry Pi:
- **Fail-Safe Start State:** The watchdog boots into an active failsafe (halted) state and remains halted until the first valid command frame arrives, proving the command link is alive before any motion is permitted.
- **Loss of Communication:** Monitors incoming command heartbeats from **either** `/teleop_cmd_vel` or `/nav_cmd_vel` (so autonomous Phase 2 driving does not falsely trip the timeout). If no command arrives within **250 ms** (`comms_timeout_sec`), the watchdog continuously publishes zero-velocity vectors to `/failsafe_cmd_vel`.
- **Recovery Hysteresis:** Once communication resumes, the heartbeat must stay continuously fresh for **1.0 s** (`clear_debounce_sec`) before the timeout latch auto-clears (`auto_clear_comms_timeout: true`), preventing halt/drive chatter on a flaky Wi-Fi link.
- **Sensor Failure:** *(Planned - not yet implemented)* Will monitor operational heartbeat streams from `rplidar_node` and `ultrasonic_driver_node` once those drivers land (currently no sensor driver code exists in `src/`).
- **Low Battery Warning:** Monitors `/battery_status`. If system voltage drops below **10.5 V** (`min_battery_voltage`), software halts motion and flags an error to `/sys_health`. Readings at or below 0.1 V are ignored as "unconnected". *(Currently disabled — `enable_battery_check: false` until the voltage divider is wired; firmware telemetry reports `0.00` V.)*
- **Manual Failsafe Reset:** Active failsafe states can be cleared by calling the `/reset_failsafe` service (`std_srvs/srv/Trigger`).
- **Health Telemetry:** Publishes `/sys_health` (`std_msgs/msg/Bool`, `true` = healthy) at 25 Hz so Foxglove can display live watchdog status.

### 3. Command Arbitration (`cmd_vel_mux`)
The `cmd_vel_mux` node is the single gatekeeper writing to `/cmd_vel`, enforcing strict priority arbitration between command sources:
1. `/failsafe_cmd_vel` — **Priority 1 (highest):** watchdog zero-velocity halt.
2. `/teleop_cmd_vel` — **Priority 2:** manual operator gamepad commands.
3. `/nav_cmd_vel` — **Priority 3:** autonomous Nav2 commands.

Safety behaviours:
- **Stale Channel Expiry:** Any input channel older than **250 ms** (`source_timeout_sec`) is ignored; if all channels are stale, the mux publishes a safe zero-velocity `Twist` so motors never coast on an outdated command.
- **Operator Lockout:** The `/set_operation_mode` service (`std_srvs/srv/SetBool`) forces a software lockout (`false`) that outputs zero velocity regardless of any input channel.
- **Best-Effort QoS:** The entire command chain (`/teleop_cmd_vel`, `/failsafe_cmd_vel`, `/nav_cmd_vel`, `/cmd_vel`) uses best-effort QoS so stale commands are never queued and replayed to a lagging subscriber.
- **Diagnostics:** Publishes a `DiagnosticArray` on `/diagnostics` at 25 Hz reporting the active source, lockout state, per-channel freshness, and output linear velocity for Foxglove monitoring.

### 4. Firmware-Level Failsafe (`arduino_mega_control.ino`)
The Arduino Mega firmware enforces its own independent safety layer beneath the ROS 2 stack:
- **Serial Command Failsafe:** If no valid `<L_speed,R_speed>` frame arrives within **250 ms**, the firmware drives both ESCs to neutral (1500 µs) regardless of the last commanded speed.
- **ESC Arming Delay:** On boot, the firmware holds a neutral 1500 µs pulse for **2.5 s** before accepting drive commands, matching Mtronics Viper Marine 15A arming requirements.
- **Deadband Protection:** Commands within ±0.01 of zero map to neutral to prevent ESC crawl.

---

## Getting Started & Installation

### Prerequisites
* **ROS 2 Lyrical** installed on Ubuntu 26.04 LTS (Windows 11 + WSL2 Ubuntu 26.04 or Native Ubuntu Desktop for Operator PC; Ubuntu 26.04 Server 64-bit for Raspberry Pi 4B).

* `colcon` build tools (`python3-colcon-common-extensions`, `python3-rosdep`), `python3-serial`, and standard ROS 2 packages (`ros-lyrical-joy`, `ros-lyrical-teleop-twist-joy`, `ros-lyrical-foxglove-bridge`).

* **Foxglove Studio** (Desktop App or Web UI) on the Operator Base Station PC.

* **Shared Network & Domain:** Both Operator PC and Raspberry Pi 4B must connect to the same Wi-Fi network/mobile hotspot and export `ROS_DOMAIN_ID=1`.

> **Network & Credentials Note:** The SSH and WebSocket commands below use the dedicated bench credentials (`roboporter@roboporter-rpi4`) and current mobile hotspot IP (`10.218.149.183`). Because phone hotspots assign dynamic DHCP addresses on reconnection, verify the Pi's current IP (or use `roboporter-rpi4.local` via mDNS) if the connection changes.

### Operator Base Station Setup
1. Clone the repository into your ROS 2 workspace:
   ```bash
   git clone https://github.com/your-org/Roboporter-V4.git ~/roboporter_ws
   cd ~/roboporter_ws
   ```
2. Install ROS 2 Teleop & Gamepad Dependencies:
   ```bash
   sudo apt update
   sudo apt install -y \
     ros-lyrical-joy \
     ros-lyrical-teleop-twist-joy \
     joystick \
     python3-rosdep \
     python3-colcon-common-extensions
   ```
3. **Configure Shell Environment (`ROS_DOMAIN_ID=1`):**

   ```bash
   echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc
   echo "export ROS_DOMAIN_ID=1" >> ~/.bashrc
   source ~/.bashrc
   
   ```

4. **Configure Gamepad Input (8BitDo Ultimate 2.4 GHz / USB):**

   * **Default (Windows 11 + WSL2):**
     Stock WSL2 kernels omit `xpad`/`joydev`, so Windows polls XInput natively and forwards UDP packets (`127.0.0.1:5005`) into WSL2:

     1. Ensure `%USERPROFILE%\.wslconfig` contains:

        ```
        [wsl2]
        networkingMode=mirrored
        
        ```

        *(Run `wsl --shutdown` in PowerShell if newly created).*

     2. In **Windows PowerShell (Administrator)**, allow WSL2 mirrored inbound DDS traffic:

        ```powershell
        Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
        
        ```

     3. Keep the 8BitDo receiver attached to Windows (not bound via `usbipd`) and run `tools/wsl_gamepad_bridge/win_joy_sender.py` on Windows alongside `tools/wsl_gamepad_bridge/wsl_joy_bridge.py` in WSL2.

   * **Alternative (Native Ubuntu Desktop):**
     Plug the 8BitDo Ultimate receiver into a USB port (set mode switch to **X-Input**), verify `/dev/input/js0` enumerates, and run the standard ROS 2 driver:

     ```bash
     ls -l /dev/input/js*
     ros2 run joy joy_node
     
     ```

### Onboard Raspberry Pi 4B Setup
1. **Connect via SSH & Configure Base Ubuntu 26.04 / ROS 2 Lyrical Environment:**

   ```bash
   # Note: 10.218.149.183 is the specific phone hotspot IP used during bench testing; update if DHCP reassigns it
   ssh roboporter@10.218.149.183
   
   ```

   On the Raspberry Pi, ensure UTF-8 locale, mDNS (`avahi-daemon`), and ROS 2 Lyrical packages are installed:

   ```bash
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y locales avahi-daemon software-properties-common curl
   sudo locale-gen en_US en_US.UTF-8
   sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
   sudo systemctl enable --now avahi-daemon
   
   sudo add-apt-repository universe -y
   export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
   curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
   sudo dpkg -i /tmp/ros2-apt-source.deb
   
   sudo apt update
   sudo apt install -y \
     ros-lyrical-ros-base \
     python3-colcon-common-extensions \
     python3-rosdep \
     python3-serial \
     ros-lyrical-foxglove-bridge
   
   ```
2. **Configure Serial Permissions (`dialout`) & Persistent `/dev/ttyACM1` Udev Rule:**

   ```basha
   sudo usermod -aG dialout $USER
   echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0042", SYMLINK+="ttyACM1", MODE="0666"' | sudo tee /etc/udev/rules.d/99-roboporter-serial.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   
   ```

3. **Clone Workspace & Configure `~/.bashrc`:**

   ```bash
   git clone https://github.com/your-org/Roboporter-V4.git ~/roboporter_ws
   echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc
   echo "export ROS_DOMAIN_ID=1" >> ~/.bashrc
   sudo reboot
   
   ```

4. **Compile & Flash Arduino Mega 2560 R3 Firmware (`arduino-cli`):**
   Ensure the ESC red `+5V` BEC wire is isolated/unconnected. Leave the AMT102-V encoder DIP switches at their factory preset (`0 0 0 0` = `2048 PPR` / `8192 CPR`) — do **not** reconfigure them, as odometry scaling assumes the factory setting. Then compile and upload `firmware/arduino_mega_control/`:

   ```bash
   curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sh
   sudo mv bin/arduino-cli /usr/local/bin/
   arduino-cli core update-index && arduino-cli core install arduino:avr
   
   cd ~/roboporter_ws/firmware/arduino_mega_control
   arduino-cli compile --fqbn arduino:avr:mega .
   arduino-cli upload -p /dev/ttyACM1 --fqbn arduino:avr:mega .
   
   ```

---

## Building & Running the System

### 1. Build the Workspace
On both the **Operator PC** and **Raspberry Pi 4B**:

```bash
cd ~/roboporter_ws
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
echo "source ~/roboporter_ws/install/setup.bash" >> ~/.bashrc

```

### 2. Configure Fast DDS Discovery Server (Recommended — Fixes Slow DDS Discovery)

> **Why this is needed:** By default, ROS 2 (Fast DDS) discovers peers on the network via **multicast** (port 7400). Multicast over Wi-Fi — especially through a phone hotspot and WSL2 mirrored networking — is frequently dropped or severely delayed, which can cause the Raspberry Pi to take **several minutes** to register teleop inputs from the Operator PC. Running a **Fast DDS Discovery Server** converts all discovery traffic to **unicast TCP** against a single known endpoint, reducing discovery time from minutes to under a second.

1. **Start the discovery server on the Raspberry Pi 4B** (run this before any ROS 2 nodes, e.g. in a dedicated SSH terminal or as a background service):

   ```bash
   export ROS_DOMAIN_ID=1
   fastdds discovery -i 0 -p 11811
   ```

   > To run it automatically at boot, create a systemd service (e.g. `/etc/systemd/system/dds-discovery.service`) that executes the command above as the `roboporter` user.

2. **Point both machines at the discovery server** by exporting `ROS_DISCOVERY_SERVER` before launching any ROS 2 nodes. Add to `~/.bashrc` on **both** the Operator PC (WSL2) and the Raspberry Pi 4B:

   ```bash
   export ROS_DISCOVERY_SERVER=10.218.149.183:11811
   ```

   *(Update the IP if the hotspot DHCP address changes; `roboporter-rpi4.local` may also work if mDNS resolves correctly.)*

> **Note:** All ROS 2 nodes on both machines must use the same `ROS_DOMAIN_ID=1` and the same discovery server address. If the discovery server is unreachable, nodes fall back to default multicast discovery and the slow-deployment behaviour returns.

### 3. Launch Bringup Launch Files (Standard Operation) (Not implemented - needs checking)
Plug in the 8BitDo gamepad and launch the teleop pipeline:
* **Operator PC:**

  ```
  ros2 launch roboporter_bringup operator_pc.launch.py
  
  ```

* **Raspberry Pi 4B (via SSH):**

  ```
  ros2 launch roboporter_bringup robot_onboard.launch.py
  
  ```

### 4. Modular Multi-Terminal Execution (Development & Debugging)

1. **Operator PC — Gamepad Input & Teleop Pipeline (`ROS_DOMAIN_ID=1`):**

   * **Windows PowerShell (Default XInput Sender):** *(Do not click inside this console window after starting, as Windows QuickEdit pauses polling)*

     ```
     py -3 "$env:USERPROFILE\Programming\ELE407\Roboporter-V4\tools\wsl_gamepad_bridge\win_joy_sender.py"
     
     ```

   * **WSL2 Terminal 1 (`/joy` UDP Bridge):** *(Skip and run `ros2 run joy joy_node` instead if on native Ubuntu)*

     ```
     export ROS_DOMAIN_ID=1
     python3 ~/roboporter_ws/tools/wsl_gamepad_bridge/wsl_joy_bridge.py
     
     ```

   * **WSL2 Terminal 2 (`teleop_twist_joy_node`):**

     ```
     export ROS_DOMAIN_ID=1
     source ~/roboporter_ws/install/setup.bash
     ros2 launch roboporter_teleop teleop.launch.py
     
     ```

2. **Raspberry Pi 4B — Safety Arbitration, Serial Bridge & Telemetry (`ssh roboporter@10.218.149.183`):**

   * **RPi SSH Terminal 1 (`watchdog_node` + `cmd_vel_mux`):**

     ```
     export ROS_DOMAIN_ID=1
     source ~/roboporter_ws/install/setup.bash
     ros2 launch roboporter_safety safety.launch.py
     
     ```

   * **RPi SSH Terminal 2 (`arduino_bridge_node`):**

     > **Note:** Odometry integration is currently disabled (encoder ISRs are commented out in the firmware), so `/odom` publishes an all-zero placeholder. The `counts_per_rev` and `wheel_radius_m` parameters are not yet active.

     ```
     export ROS_DOMAIN_ID=1
     source ~/roboporter_ws/install/setup.bash
     ros2 run roboporter_drivers arduino_bridge_node --ros-args \
       -p serial_port:=/dev/ttyACM1 \
       -p wheel_separation_m:=0.45
     
     ```

   * **RPi SSH Terminal 3 (`foxglove_bridge` Telemetry Gateway):**

     ```
     export ROS_DOMAIN_ID=1
     ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
     
     ```

   *(Confirm `LED_BUILTIN` (`D13`) on the Arduino Mega is solid **ON** before releasing the 12V Hardware E-Stop. Hold `LB` (`buttons[4]`) on the 8BitDo gamepad to enable driving; hold `RB` (`buttons[5]`) for turbo scaling).*

### 5. Open Diagnostic Interface (Foxglove Studio)
1. Launch **Foxglove Studio** on the Operator PC (Desktop App or `https://app.foxglove.dev`).

2. Select **Open Connection** $\rightarrow$ **Foxglove WebSocket** and enter `ws://10.218.149.183:8765` *(specific phone hotspot IP for `roboporter-rpi4`; update if hotspot DHCP changes)*.

3. Import the dashboard layout from `config/foxglove_dashboard.json` (plotting `/cmd_vel.linear.x` vs. `/odom.twist.twist.linear.x` alongside `/sys_health` and `/battery_status`).

   > **Note:** Some dashboard panels (`/scan`, `/ultrasonic/ranges.range`, and the 3D view following `laser_frame`) reference sensor topics and TF frames that are not published yet — those panels will stay empty until the LiDAR/ultrasonic drivers and URDF land.

4. **Closed-Loop Discrete Velocity PID Controls (NOT IMPLEMENTED):**
   > ⚠️ The `<PID,1>` and `<GAIN,Kp,Ki,Kd>` serial commands documented here are **not implemented** in the current firmware, which runs open-loop PWM only (encoder ISRs are commented out). This section is retained as a design note for future closed-loop work.

   Inject a clean `0.25 m/s` step input onto `/teleop_cmd_vel` to record step-response curves in Foxglove Studio (`Ctrl+C` tests the `<250 ms` watchdog cutoff):

   ```
   export ROS_DOMAIN_ID=1
   ros2 topic pub -r 25 /teleop_cmd_vel geometry_msgs/msg/Twist \
     "{linear: {x: 0.25, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
   
   ```

---

## Gazebo Digital Twin & Phase 2 Groundwork

> **Status: PENDING.** The `roboporter_description` and `roboporter_gazebo` packages are currently empty placeholders (directory scaffolding only). The URDF model, Gazebo worlds, and `gazebo_sim.launch.py` are planned work that depends on finalizing the RPLiDAR A1M8 + HC-SR04 sensor mounting (see `docs/Phase 1: Remote Control Setup.md`, task 3.2b).

Once implemented, the digital twin will prepare for Phase 2 (full point-to-point autonomy using `Nav2`, `BehaviorTree.CPP`, and `SLAM Toolbox`) by simulating the Roboporter chassis and the Mappin Building floor plan, exposing identical ROS 2 topic/service interfaces as the physical hardware for safe software testing without operational risk or chassis wear.

---

## License
Distributed under the MIT License. See `LICENSE` for more information.