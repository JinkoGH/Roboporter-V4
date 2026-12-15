Vscode and github fails to render mermaid graph properly. Use https://mermaid.live/edit

Abstracted command priority & arbitration flow — derived from the README "Safety & Failsafe Logic" section. Parameter values and topic-level detail live in the README; node/interface detail lives in `docs/New System Architecture.md`.

**Legend:** solid arrows = command flow · dashed arrows = monitoring / service calls · red = halt path · green = drive path

```mermaid
---
title: Command Priority Flow (cmd_vel_mux Arbitration)
---
flowchart TD
    teleop["/teleop_cmd_vel<br/>(Priority 2 — operator gamepad)"]
    nav["/nav_cmd_vel<br/>(Priority 3 — autonomous, future)"]
    failsafe["/failsafe_cmd_vel<br/>(Priority 1 — watchdog halt)"]

    mux{{"cmd_vel_mux<br/>priority arbitration"}}
    out["/cmd_vel → Arduino Bridge"]

    lockout["/set_operation_mode<br/>(operator lockout service)"]
    stale["Stale channel expiry<br/>(250 ms per channel)"]

    failsafe ==>|"highest priority wins"| mux
    teleop -->|"used when no higher source is fresh"| mux
    nav -->|"lowest priority"| mux
    lockout -.->|"forces zero output regardless of inputs"| mux
    stale -.->|"stale channels ignored;<br/>all stale → safe zero"| mux

    mux ==>|"selected channel"| out

    %% Styling
    style failsafe fill:#ffebee,stroke:#c62828,stroke-width:2px;
    style out fill:#e8f5e9,stroke:#2e7d32,stroke-width:2px;
```

---

## Safety & Failsafe State Flow

End-to-end view of the two-tier safety system: hardware e-stop, software watchdog, and firmware failsafe.

```mermaid
---
title: Safety & Failsafe State Flow (Two-Tier Safety System)
---
flowchart TD
    boot(["System boot"]) --> halt1["Watchdog boots HALTED<br/>(fail-safe start state)"]
    halt1 -->|"first valid command frame<br/>proves link is alive"| running["Command link established"]

    running -->|"heartbeat from either<br/>/teleop_cmd_vel or /nav_cmd_vel"| running
    running -->|"no heartbeat within 250 ms"| latch["Failsafe LATCHED<br/>zero-velocity published continuously"]
    latch -->|"heartbeat fresh for 1.0 s<br/>(recovery hysteresis)"| running
    latch -.->|"/reset_failsafe service<br/>(manual clear)"| running

    running -->|"battery < 10.5 V"| latch
    running -.->|"sensor heartbeat lost"| latch

    running ==>|"/cmd_vel (best-effort QoS)"| fw["Arduino Mega firmware"]

    fw -->|"valid frame within 250 ms"| drive["Drive ESCs<br/>(±0.01 deadband → neutral)"]
    fw -->|"no frame within 250 ms"| neutral["ESCs → neutral 1500 µs<br/>(firmware failsafe, independent of ROS)"]
    boot -->|"2.5 s arming delay"| neutral

    estop(["Physical e-stop button"]) ==>|"hard-cuts 12V to ESCs<br/>(Pi stays powered for logging)"| motors(["Chassis halted"])

    %% Styling
    style latch fill:#ffebee,stroke:#c62828,stroke-width:2px;
    style neutral fill:#ffebee,stroke:#c62828;
    style estop fill:#ffcdd2,stroke:#b71c1c,stroke-width:2px;
    style motors fill:#eeeeee,stroke:#616161;
```