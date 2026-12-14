Vscode and github fails to render mermaid graph properly. Use https://mermaid.live/edit

Abstracted computation graph — primary data flows only. Node-level and topic-level detail lives in the tables in `docs/New System Architecture.md`.

**Legend:** solid arrows = command / data flow · dashed arrows = telemetry & monitoring · thick arrows = physical hardware links

```mermaid
---
title: Computation Graph
---
flowchart LR
    subgraph PC ["Operator PC (Remote Base Station)"]
        gamepad["8BitDo Gamepad"]
        teleop["Teleop Processing"]
        foxglove_ui["Foxglove Studio (Monitoring UI)"]
    end

    subgraph RPi ["Raspberry Pi 4B (ROS 2 Host)"]
        safety["Safety & Arbitration Layer<br/>(watchdog + mux)"]
        bridge["Arduino Bridge"]
        gateway["Telemetry Gateway<br/>(foxglove_bridge)"]
        sensors["Sensor Drivers<br/>(LiDAR + Ultrasonic)"]
    end

    subgraph HW ["Drive Hardware"]
        mega["Arduino Mega 2560 R3<br/>(firmware control loop)"]
        escs["Mtronics ESCs & Motors"]
        encoders["AMT102-V Encoders"]
    end

    %% Primary command flow
    gamepad -->|"gamepad input"| teleop
    teleop ==>|"teleop commands (Wi-Fi)"| safety
    safety ==>|"arbitrated cmd_vel"| bridge
    bridge ==>|"framed serial commands<br/>@ 115200 / 25 Hz"| mega
    mega ==>|"PWM signals"| escs

    %% Feedback flow
    encoders ==>|"quadrature ticks"| mega
    mega -.->|"telemetry (ticks, voltage)"| bridge
    bridge -.->|"/battery_status"| safety
    bridge -.->|"/odom"| gateway

    %% Telemetry flow to operator
    gateway -.->|"WebSocket stream (Wi-Fi)"| foxglove_ui

    %% Planned sensor flows
    sensors -.->|"/scan, ranges"| gateway

    %% Styling
    classDef planned fill:#ffffff,stroke:#9e9e9e,stroke-dasharray: 4 4;
    class sensors planned;
```