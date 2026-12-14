# System Architecture

Communication within the Roboporter framework is divided across continuous high-frequency data streams (Topics), deterministic two-way transactions (Services), and long-running goal-oriented tasks (Actions).

- **Topic (pub/sub):** continuous, asynchronous streams (telemetry, velocity loops, sensor feeds)
- **Service (request/response):** quick, two-way state changes or resets
- **Action (goal/result/feedback):** long-running tasks with periodic feedback (reserved for the navigation phase)

**Status legend:** ✅ Implemented · 🚧 Pending task · ⏳ Planned (not yet implemented)

### Table 1a — Node Inventory

| Node | Package | Runs On | Responsibility | Status |
|---|---|---|---|---|
| `joy_node` | ros2 launch  | Operator PC | Publishes raw gamepad input on `/joy` | ✅ |
| `teleop_twist_joy_node` | teleop_twist_joy | Operator PC | Converts joystick input to `/teleop_cmd_vel` | ✅ |
| `watchdog_node` | roboporter_safety | RPi 4B | Command heartbeat supervision, failsafe latching & auto-clear, battery monitoring | ✅ |
| `cmd_vel_mux` | roboporter_safety | RPi 4B | Priority arbitration of command sources; publishes channel diagnostics | ✅ |
| `arduino_bridge_node` | roboporter_drivers | RPi 4B | Serial bridge to Arduino Mega; odometry & battery telemetry | ✅ |
| `foxglove_bridge` | foxglove_bridge (official) | RPi 4B | WebSocket telemetry gateway (TCP port 8765) | ✅ |
| `rplidar_node` | — | RPi 4B | RPLiDAR A1M8 driver → `/scan` | ⏳ |
| `ultrasonic_driver_node` | — | RPi 4B | HC-SR04 driver → `/ultrasonic/ranges` | ⏳ |

> **Note:** The Arduino Mega firmware (`embedded_control_loop`) is not a ROS node — it runs bare-metal on the MCU and is documented in the hardware mapping table.

### Table 1b — Interface Registry

| Node | Direction | Name | Interface | Message Type | Notes |
|---|---|---|---|---|---|
| `joy_node` | pub | `/joy` | Topic | `sensor_msgs/msg/Joy` | USB HID / 2.4 GHz RF gamepad |
| `teleop_twist_joy_node` | sub | `/joy` | Topic | `sensor_msgs/msg/Joy` | |
| `teleop_twist_joy_node` | pub | `/teleop_cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Sent to RPi over Wi-Fi |
| `watchdog_node` | sub | `/teleop_cmd_vel`, `/nav_cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Heartbeat from either clears timeout; 1.0 s clear-debounce |
| `watchdog_node` | sub | `/battery_status` | Topic | `std_msgs/msg/Float32` | 10.5 V threshold, ≤0.1 V ignore logic |
| `watchdog_node` | pub | `/failsafe_cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Zero velocity while latched |
| `watchdog_node` | pub | `/sys_health` | Topic | `std_msgs/msg/Bool` | `true` = healthy |
| `watchdog_node` | srv  | `/reset_failsafe` | Service | `std_srvs/srv/Trigger` | Clears failsafe latch |
| `cmd_vel_mux` | sub | `/failsafe_cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Priority 1 (highest) |
| `cmd_vel_mux` | sub | `/teleop_cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Priority 2 |
| `cmd_vel_mux` | sub | `/nav_cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Priority 3; stale channels ignored → zero output |
| `cmd_vel_mux` | pub | `/cmd_vel` | Topic | `geometry_msgs/msg/Twist` | Best-effort QoS to bridge |
| `cmd_vel_mux` | pub | `/diagnostics` | Topic | `diagnostic_msgs/msg/DiagnosticArray` | Active channel & health |
| `cmd_vel_mux` | srv  | `/set_operation_mode` | Service | `std_srvs/srv/SetBool` | Manual vs failsafe-lockout override |
| `arduino_bridge_node` | sub | `/cmd_vel` | Topic | `geometry_msgs/msg/Twist` | From mux, best-effort QoS |
| `arduino_bridge_node` | pub | `/odom` | Topic | `nav_msgs/msg/Odometry` | 🚧 Header-only frames; encoder pose integration |
| `arduino_bridge_node` | pub | `/battery_status` | Topic | `std_msgs/msg/Float32` | 🚧 Firmware currently reports placeholder 0.00 V |
| `arduino_bridge_node` | srv  | `/reset_odometry` | Service | `std_srvs/srv/Trigger` | Resets stored encoder tick counters |
| `arduino_bridge_node` | srv  | `/calibrate_encoders` | Service | `std_srvs/srv/SetBool` | ⛔ Stub — calibration flow lives on the firmware branch |
| `rplidar_node` ⏳ | pub | `/scan` | Topic | `sensor_msgs/msg/LaserScan` | USB UART `/dev/ttyUSB0` |
| `ultrasonic_driver_node` ⏳ | pub | `/ultrasonic/ranges` | Topic | `sensor_msgs/msg/Range` | GPIO / USB serial `/dev/ttyACM0` |
| `foxglove_bridge` | sub | `/scan`, `/odom`, `/tf`, `/sys_health`, `/diagnostics` | Topic | — | Forwards all to Foxglove Studio over WebSocket |


---

## Hardware Component to ROS 2 Software Mapping

Message and service types are documented in Table 1b; this table maps physical components to their connection and owning software only.

| Physical Component | Role | Connected To | Physical Interface | ROS 2 Software | Status |
|---|---|---|---|---|---|
| **8BitDo Ultimate gamepad** | Manual operator input | Operator PC | USB HID / 2.4 GHz RF | `joy_node` → `/joy` | ✅ |
| **Operator laptop** | Teleop processing & UI monitoring | Wi-Fi ↔ RPi 4B | TCP (WebSocket :8765) | `teleop_twist_joy_node`, Foxglove Studio | ✅ |
| **Raspberry Pi 4B** | High-level host, safety controller, telemetry gateway | — | — | `watchdog_node`, `cmd_vel_mux`, `arduino_bridge_node`, `foxglove_bridge` | ✅ |
| **Slamtec RPLiDAR A1M8** | 2D laser scanning | RPi 4B | USB UART `/dev/ttyUSB0` | `rplidar_node` → `/scan` | ⏳ |
| **HC-SR04 ultrasonic sensors** | Short-range obstacle detection | RPi 4B | GPIO / USB serial `/dev/ttyACM0` | `ultrasonic_driver_node` → `/ultrasonic/ranges` | ⏳ |
| **Arduino Mega 2560 R3** | Low-level motor control & encoder gateway | RPi 4B | USB serial `/dev/ttyACM1`, framed `<L,R>` ASCII @ 115200 / 25 Hz | Firmware `embedded_control_loop`; onboard 250 ms failsafe → neutral 1500 µs | ✅ |
| **AMT102-V optical encoders** | Wheel speed & pulse feedback | Arduino Mega | Quadrature channels A/B (5 V TTL) | Firmware ISRs | 🚧 |
| **Mtronics Viper Marine 15A ESCs & motors** | Drive actuation | Arduino Mega | PWM signal wires (left/right) | Firmware `Servo.writeMicroseconds`, 1000–2000 µs, ±0.01 deadband | ✅ |