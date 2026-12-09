# Repository Setup Tasks: Roboporter V4 (Phase 1)

This document outlines the tasks required to initialise, structure, and configure the `Roboporter-V4` GitHub repository for **Phase 1: Remote Control, Failsafe Arbitration & Base Platform Setup**, while establishing groundwork for **Phase 2: Autonomous Navigation (Nav2, SLAM Toolbox, BehaviorTree.CPP)**.

---

## Team Role & Skill Alignment

| Team Member | Discipline & Background | Primary Repository Responsibilities |
| :--- | :--- | :--- |
| **Ivan Gao** | MEng ECE *(ROS 2 Lead)* | Core ROS 2 packages (`bringup`, `teleop`, `safety`), serial bridge (`arduino_bridge_node`), `cmd_vel_mux` arbitration, MCU firmware scaffolding, CI/CD, and PR reviews. |
| **Yuqi Guo** | MEng ECE *(Software & Simulation)* | Sensor driver wrappers (`rplidar_node`, `ultrasonic_driver_node`), URDF/Xacro modeling (`roboporter_description`), Gazebo Mappin digital twin (`roboporter_gazebo`), Foxglove JSON layout, GitHub templates, and odometry EKF evaluation (`robot_localization`). |
| **Nurul Gasre** | MEng EEE *(Firmware & Control Signals)* | Mtronics ESC PWM bench verification, AMT102-V encoder signal testing, and hardware pinout/serial documentation inputs. |
| **Cenk Akan** | MEng EEE *(Power, Chassis & Diagnostics)* | Power distribution, hardware E-stop, chassis integration, battery monitoring (voltage divider), Foxglove diagnostic metric requirements, and hardware/power mapping verification. |

---
---

## Master Task Allocation & Priority Matrix

| Category | Task ID & Name | Summary Description | Priority | Owner | Status |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1. Repo Admin & Governance** | **1.1–1.4 Repo & Branch Setup** | Initialise repo, add license, ROS 2/Arduino `.gitignore`, and branch protections on `main` and `dev`. | **Completed** | **Ivan** | Done |
| **1. Repo Admin & Governance** | **1.5 GitHub Actions CI/CD** | Automate `colcon build`, `colcon test`, and linters on pull requests. | **Low** | **Ivan** | Done |
| **1. Repo Admin & Governance** | **1.6 Issue & PR Templates** | Create templates for Bug Reports, Feature Requests, and Hardware Integration Tests. | **Low** | **Yuqi** | Pending |
| **2. Core Control & Safety** | **2.1 Colcon Workspace Layout** | Establish root directory structure (`src/`, `firmware/`, `config/`, `docs/`, `Images/`). | **Completed** | **Ivan** | Done |
| **2. Core Control & Safety** | **2.2 Core ROS 2 Packages** | `roboporter_bringup`, `roboporter_teleop`, `roboporter_safety`. | **Critical** | **Ivan** | **In progress**  |
| **2. Core Control & Safety** | **2.3 MCU Firmware** | Serial command parsing, ESC PWM, failsafe, AMT102-V encoder ISRs. | **Critical** | **Ivan** *(repo)* / **Nurul** *(bench PWM)* | **In progress**  |
| **2. Core Control & Safety** | **2.4 Multiplexer Rules Config** | `config/cmd_vel_mux.yaml` priorities: Failsafe (1), Teleop (2), Nav2 (3). | **Critical** | **Ivan** | Done |
| **2. Core Control & Safety** | **2.5 Teleop Gamepad Config** | `config/teleop_config.yaml` mappings, deadzones, velocity limits. | **High** | **Ivan** | Done |
| **3. Diagnostics, Sensors & Sim** | **3.1 Foxglove Studio Layout** | `config/foxglove_dashboard.json` + Foxglove Studio setup for `/sys_health`, `/battery_status`, `/odom`. | **High**  | **Yuqi** / Ivan | Done  |
| **3. Diagnostics, Sensors & Sim** | **3.2a Microcontroller Serial Bridge** | `arduino_bridge_node`: `/cmd_vel` → serial, telemetry parsing, `/odom`, `/battery_status`. | **Critical** | **Ivan** | Done  |
| **3. Diagnostics, Sensors & Sim** | **3.2b Sensor Drivers & Simulation** | `rplidar_node`, `ultrasonic_driver_node` wrappers, URDF, Gazebo Mappin world. | **Low** *(Late Phase 1 / Phase 2 prep)* | **Yuqi** | Pending |
| **4. System Documentation** | **4.1 Architecture Diagrams** | Mermaid.js sources and SVGs for Computation Graph and Layered Abstraction Diagram. | **Completed** | **Ivan** | Done |
| **4. System Documentation** | **4.2 Hardware & Topic Mapping** | Document MCU pinouts, serial device paths, and ROS 2 topic/service tables in `docs/hardware_mapping.md`. | **Medium → High**  | **Nurul & Cenk** *(inputs)* / **Ivan** *(commit)* | Pending |
| **5. Floor Readiness & Remote Operation** *(new)* | **5.1 Network Reliability & Latency Budget** | Measure/record PC↔Pi DDS latency & packet loss over hotspot; decide hotspot vs dedicated AP; verify 2.4 GHz gamepad/Wi-Fi coexistence at range. | **High** | **Ivan** | Pending |
| **5. Floor Readiness & Remote Operation** | **5.2 Power System Finalisation** | Battery capacity/runtime calc, Pi brown-out protection, common-ground verification, fuse/connector ratings, **battery voltage divider wiring + `enable_battery_check` activation**. | **High** | **Cenk** | Pending |
| **5. Floor Readiness & Remote Operation** | **5.3 Chassis Integration Gate** | Wheels, shafts, motor/gearbox mounts, AMT102-V brackets adapted; sensor mounts. | **High** *(critical path)* | **Nurul & Cenk** | Pending (HW-3, ~3-week lead time) |
| **5. Floor Readiness & Remote Operation** | **5.4 Onboard Autonomy of Operation** | `systemd` auto-launch of `robot_onboard.launch.py`; ros2 bag / log rotation for post-mortem capture. | **Medium** | **Ivan** | Pending |
| **5. Floor Readiness & Remote Operation** | **5.5 Odometry Validation** | Tape-measure distance test (<2% error over 5 m); evaluate `robot_localization` EKF (+ optional IMU BOM decision). | **High** | **Ivan** / **Yuqi** | Pending (gated by 4.2b) |
| **5. Floor Readiness & Remote Operation** | **5.6 Serial Protocol Hardening** | Checksum or sequence counter on `<L,R>` frames; log serial frame-loss rate in bench/floor reports. | **Medium** | **Ivan** | Pending |
| **5. Floor Readiness & Remote Operation** | **5.7 Floor Trial Protocol** | Spotters, bounded test area, measured (not just observed) failsafe latency, graduated speed-limit sign-off. | **High** | **Nurul & Cenk** + all | Pending |

---

## Task Breakdown

### 1. Repository Administration, Governance & CI/CD

- [X] **1.1 Create Repository** — `[Priority: High]` | **Owner:** Ivan
  - Initialise the `Roboporter-V4` GitHub repository under the team organization/account.
- [X] **1.2 License & Metadata** — `[Priority: Low]` | **Owner:** Ivan
  - Add project description, repository topics, and open-source `LICENSE`.
- [X] **1.3 Baseline `.gitignore`** — `[Priority: High]` | **Owner:** Ivan
- [X] **1.4 Branch Protection Rules** — `[Priority: High]` | **Owner:** Ivan
  - Protect `main` and `dev`, enforcing pull request (PR) reviews before merging.
- [X] **1.5 GitHub Actions CI/CD Workflow (`.github/workflows/ros_ci.yml`)** — `[Priority: Medium]` | **Owner:** Ivan
  - Automate ROS 2 workspace compilation (`colcon build`) on every PR into `dev` or `main`.
  - Execute automated unit tests (`colcon test`) and code linters (`ament_flake8`, `ament_cpplint`, `ament_pep257`).
- [ ] **1.6 Issue & Pull Request Templates (`.github/`)** — `[Priority: Low]` | **Owner:** Yuqi

### 2. Core Control, Teleoperation & Safety Architecture

- [X] **2.1 Colcon Workspace Root Layout** — `[Priority: High]` | **Owner:** Ivan
- [ ] **2.2 Core ROS 2 Packages (`src/`)** — `[Priority: Critical]` | **Owner:** Ivan
  - `roboporter_teleop` ✅ done (bench-verified via 4.1b); `roboporter_safety` ✅ done.
  - ⚠️ **`roboporter_bringup` launch files (`operator_pc.launch.py`, `robot_onboard.launch.py`) are still PENDING — this is a hard dependency for floor operation (5.4), not just demo polish.**
- [ ] **2.3 Embedded Microcontroller Firmware (`firmware/arduino_mega_control/`)** — `[Priority: Critical]` | **Owner:** Ivan *(repo)* / Nurul *(bench PWM)*
  - Serial command parsing, 250 ms timeout failsafe, dual ESC PWM ✅ **done (4.1a/b)**.
  - **AMT102-V quadrature encoder ISRs
- [X] **2.4 Command Multiplexer Configuration** — `[Priority: Critical]` | **Owner:** Ivan
- [X] **2.5 Gamepad Teleoperation Configuration** — `[Priority: High]` | **Owner:** Ivan

### 3. Telemetry Diagnostics, Sensor Drivers & Simulation Groundwork

- [X] **3.1 Foxglove Studio Dashboard Layout** — `[Priority: High]` *(raised from Low: required for 4.2d PID tuning)* | **Owner:** Yuqi
  - **Verification gate:** confirm `config/foxglove_dashboard.json` is committed to the repo and imports cleanly in Foxglove Studio *before* starting 4.2c/4.2d tuning.
- [X] **3.2a Microcontroller Serial Bridge** — `[Priority: Critical]` | **Owner:** Ivan
  - Open-loop `<L,R>` transmission + telemetry parsing ✅ done.
  - Kinematics (`counts_per_rev=1024.0`, `wheel_radius_m=0.130`) activates with 4.2b; protocol hardening tracked under 5.6.
- [ ] **3.2b Sensor Drivers & Simulation Packages** — `[Priority: Low — Late Phase 1 / Phase 2 prep]` | **Owner:** Yuqi

### 4. System Architecture & Hardware Documentation

- [X] **4.1 Software Architecture & Computation Diagrams** — `[Priority: Completed]` | **Owner:** Ivan
- [ ] **4.2 Hardware Pinout & ROS Interface Mapping (`docs/hardware_mapping.md`)** — `[Priority: High]` *(raised from Medium — floor trials 5.7 depend on it)* | **Owner:** Nurul & Cenk *(inputs)* / Ivan *(commit)*
  - Consolidate: Arduino PWM (`D9`/`D10`) & ISR pins (`D2,3,18,19`), AMT102-V 5-pin wiring & DIP setting (`0 0 1 1`), battery voltage divider pins, Pi cooling-fan GPIO pins, udev paths (`/dev/ttyACM1`), and ROS 2 topic/service tables.

### 5. Floor Readiness & Remote Operation *(new category — required for the re-evaluated goal)*

- [ ] **5.1 Network Reliability & Latency Budget** — `[Priority: High]` | **Owner:** Ivan
  - Measure end-to-end `/joy` → `/cmd_vel` latency and packet loss (PC ↔ hotspot ↔ Pi); record go/no-go threshold for floor driving.
  - Test 8BitDo Ultimate (2.4 GHz) at intended operating range with hotspot Wi-Fi active (coexistence check).
  - Decide addressing plan: mDNS (`roboporter-rpi4.local`) as default; evaluate a dedicated travel router/AP for robot-side Wi-Fi on floor trials. **All docs should standardise on mDNS with DHCP IP only as fallback.**
- [ ] **5.2 Power System Finalisation** — `[Priority: High]` | **Owner:** Cenk
  - Battery capacity / runtime calculation and runtime telemetry logging.
  - Pi 4B brown-out protection verification (dedicated 5.1 V/3 A USB-C PSU; ESC BEC `+5 V` isolation confirmed in 4.0).
  - Common-ground verification between Pi, Arduino, and ESCs; fuse and connector rating documentation for the 12 V path feeding both 15 A ESCs.
  - **Wire battery voltage divider; populate field 3 of the `<L,R,batt>` telemetry with real voltage; set `watchdog_node.min_battery_voltage` to match the ACTUAL pack chemistry** (current `10.5 V` is an unverified 3S assumption) and set `enable_battery_check: true`.
- [ ] **5.3 Chassis Integration Gate** — `[Priority: High — critical path]` | **Owner:** Nurul & Cenk
  - Wheels, shafts, motor/gearbox mounts; **AMT102-V bracket adaptation** (legacy brackets do not fit without modification).
  - This task is the true gate between bench demo and floor trials
- [ ] **5.4 Onboard Autonomy of Operation** — `[Priority: Medium]` | **Owner:** Ivan
  - `systemd` service to auto-launch `robot_onboard.launch.py` on Pi boot with `ROS_DOMAIN_ID=1` baked in.
  - Log rotation (`ros2 bag` or `logging`) for post-mortem capture of dropped commands.
- [ ] **5.5 Odometry Validation** — `[Priority: High]` | **Owner:** Ivan / Yuqi
  - Tape-measure acceptance test: 5 m straight-line drive, <2% distance error (gated by 4.2b).
  - Evaluate `robot_localization` EKF fusion (wheel odometry + optional IMU); **record an IMU BOM decision now** if floor autonomy is the goal.
- [ ] **5.6 Serial Protocol Hardening** — `[Priority: Medium]` | **Owner:** Ivan
  - Add checksum or sequence counter to `<L,R>` serial frames; log serial frame-loss rate during bench and floor trials.
- [ ] **5.7 Floor Trial Protocol** — `[Priority: High]` | **Owner:** Nurul & Cenk + all
  - Spotters, bounded/kill test area, and a graduated speed-limit progression (0.25 m/s bench → 0.40 m/s turbo only after bench + supervised floor sign-off).
  - Failsafe latency **measured and logged** (timestamp diff `/teleop_cmd_vel` edge → motor halt), not just observed.

---

## Workflow & Dependencies

#### Stage 1: Foundation & Hardware Audit — ✅ Complete
* Repo governance, workspace structure, and architecture diagrams complete.
* Hardware audit & bench rig prep complete (12 V + E-stop + ESC rig isolated).

#### Stage 2: Interface Definition & Core Control Scaffolding — ✅ Complete
* `roboporter_teleop`, `roboporter_safety`, `cmd_vel_mux.yaml`, `teleop_config.yaml`, and `arduino_bridge_node` implemented and bench-verified.

#### Stage 3: Unloaded Benchtop Rig Integration — ✅ Complete (4.1b signed off)
* ESC arming, mirrored polarity (`LEFT_DIR=1`, `RIGHT_DIR=-1`), dual-layer `<250 ms` failsafe, and hardware E-stop all verified on the unloaded bench rig.

#### Stage 3.5: Feedback & Closed-Loop Hardening — 🔄 Current (gates floor trials)
* **AMT102-V mounting + ISR integration (4.2a/b)** → enables `/odom`.
* **Foxglove setup (4.2c)** → enables PID tuning and live diagnostics.
* **Closed-loop PID (4.2d)** → *mandatory for floor driving* (open-loop teleop is not controllable under load and blocks Phase 2 odometry accuracy).
* **Power divider + battery watchdog (5.2)** and **serial hardening (5.6)** run in parallel.

#### Stage 4: Floor-Readiness Convergence
* Requires: **4.2b/d sign-off**, **5.1 network budget**, **5.2 power finalisation**, **5.3 chassis assembly (HW-3 critical path)**, **5.4 onboard automation**, **5.5 odometry validation**, and **5.7 trial protocol**.

#### Stage 5: Live Floor Trials & Phase 2 Prep
* Conduct supervised remote driving in Mappin Building (<250 ms end-to-end latency, measured).
* Sensors & digital twin (`3.2b`): RPLiDAR A1M8 + HC-SR04 mounting unlocks URDF/Gazebo work for Phase 2 SLAM/Nav2.

### Dependency & Workflow Diagram

```mermaid
flowchart TD
    subgraph Done ["Completed Baseline"]
        repo["1.1–1.5 Repo & Workspace (2.1)"]
        diag["4.1 Architecture Diagrams"]
        bench["Stage 3: Benchtop Rig Test <br/>(4.0 / 4.1a / 4.1b)"]
    end

    subgraph SW ["Feedback & Control Track (Stage 3.5)"]
        enc["4.2a/b AMT102-V ISRs + /odom"]
        fox["4.2c Foxglove + dashboard JSON"]
        pid["4.2d Closed-loop PID (mandatory)"]
        pwr["5.2 Battery divider + watchdog check"]
        prot["5.6 Serial hardening"]
    end

    subgraph HW ["Physical Robot Track (Hardware)"]
        chassis["HW-3 / 5.3: Wheels, Shafts,<br/>AMT102-V brackets (3-wk lead)"]
        pwrhw["5.2 Power finalisation"]
    end

    subgraph Infra ["Remote-Link Track"]
        net["5.1 Latency budget + addressing"]
        auto["5.4 systemd + logging"]
        odo["5.5 Odometry validation / EKF"]
    end

    subgraph Test ["Integration & Verification"]
        ready["Stage 4: Floor-Readiness Sign-Off<br/>(5.7 trial protocol)"]
        floor["Stage 5: Mappin Floor Trials<br/>+ Phase 2 Readiness"]
        sim["3.2b Sensors, URDF & Gazebo"]
    end

    repo --> bench
    bench --> enc
    bench --> pid
    enc --> pid
    enc --> odo
    fox --> pid
    pwr --> ready
    prot --> ready
    chassis --> ready
    pwrhw --> ready
    net --> ready
    auto --> ready
    odo --> ready
    pid --> ready
    ready --> floor
    sim --> floor

    classDef darkNode fill:#1e293b,stroke:#64748b,stroke-width:1.5px,color:#f8fafc;
    class repo,diag,bench,enc,fox,pid,pwr,prot,chassis,pwrhw,net,auto,odo,ready,floor,sim darkNode;

    style Done fill:#132a1c,stroke:#4ade80,stroke-width:2px,color:#dcfce7
    style SW fill:#2c1d0e,stroke:#fb923c,stroke-width:2px,color:#ffedd5
    style HW fill:#2c1518,stroke:#f87171,stroke-width:2px,color:#fee2e2
    style Infra fill:#0f2338,stroke:#38bdf8,stroke-width:2px,color:#e0f2fe
    style Test fill:#241436,stroke:#c084fc,stroke-width:2px,color:#f3e8ff
```
