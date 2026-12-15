Vscode and github fails to render mermaid graph properly. Use https://mermaid.live/edit

Abstracted layered software diagram — primary data flows only. Node-level and topic-level detail lives in the tables in `docs/New System Architecture.md`.

**Legend:** solid arrows = command / data flow · dashed arrows = telemetry & monitoring · thick arrows = physical hardware links

```mermaid
---
title: Layered Software Diagram
---
flowchart TD
    subgraph L1 ["Layer 1: Operator Station"]
        input["Gamepad Input"]
        teleop["Teleop Processing"]
        ui["Foxglove Studio (Monitoring UI)"]
    end

    subgraph L2 ["Layer 2: Safety & Arbitration (RPi 4B)"]
        safety["Watchdog + Command Mux<br/>(failsafe supervision, priority arbitration)"]
    end

    subgraph L3 ["Layer 3: Drivers & Telemetry (RPi 4B)"]
        bridge["Arduino Bridge<br/>(serial protocol, odometry)"]
        gateway["Telemetry Gateway<br/>(WebSocket :8765)"]
        sensors["Sensor Drivers<br/>(LiDAR, Ultrasonic)"]
    end

    subgraph L4 ["Layer 4: Embedded Control (Arduino Mega 2560 R3)"]
        firmware["Firmware Control Loop<br/>(framed serial, PWM output, 250 ms failsafe)"]
    end

    subgraph L5 ["Layer 5: Navigation (Phase 3 — Future / Inactive)"]
        nav["Planner / Controller / Actions"]
    end

    %% Primary command flow
    input --> teleop
    teleop ==>|"teleop commands (Wi-Fi)"| safety
    safety ==>|"arbitrated cmd_vel"| bridge
    bridge ==>|"framed serial @ 115200 / 25 Hz"| firmware

    %% Feedback & telemetry flows
    firmware -.->|"telemetry (ticks, voltage)"| bridge
    bridge -.->|"/battery_status"| safety
    bridge -.->|"/odom"| gateway
    gateway -.->|"WebSocket stream (Wi-Fi)"| ui

    %% Planned sensor flows
    sensors -.->|"/scan, ranges"| gateway

    %% Future navigation flow (dashed, inactive)
    nav -.->|"/nav_cmd_vel (future)"| safety

    %% Styling for planned / inactive layers
    style L5 fill:#f5f5f5,stroke:#bdbdbd,stroke-dasharray: 5 5;
    classDef planned fill:#ffffff,stroke:#9e9e9e,stroke-dasharray: 4 4;
    class nav planned;
```

**Legend:** solid arrows = command / data flow · dashed arrows = telemetry & monitoring · thick arrows = physical hardware links

Simplified Software Architecture
```mermaid 
---
title: Simplified Software Architecture
---
flowchart TD
    subgraph L1["Operator station"]
        input["Gamepad input"]
        teleop["Teleop processing"]
        ui["Monitoring UI"]
    end

    subgraph L2["Safety & arbitration"]
        safety["Watchdog + command mux"]
    end

    subgraph L3["Drivers & telemetry"]
        bridge["Command/feedback bridge"]
        gateway["Telemetry gateway"]
    end

    subgraph L4["Embedded control"]
        firmware["Firmware control loop"]
    end

    subgraph L5["Future navigation"]
        nav["Planner / controller"]
    end

    input --> teleop
    teleop ==>|"commands"| safety
    safety ==>|"arbitrated cmd_vel"| bridge
    bridge ==>|"command frames"| firmware

    firmware -.->|"feedback"| bridge
    bridge -.->|"battery / health"| safety
    bridge -.->|"odometry"| gateway
    gateway -.->|"telemetry stream"| ui

    nav -.->|"future nav commands"| safety

    style L5 fill:#f5f5f5,stroke:#bdbdbd,stroke-dasharray: 5 5;
    classDef planned fill:#ffffff,stroke:#9e9e9e,stroke-dasharray: 4 4;
    class nav planned;
```