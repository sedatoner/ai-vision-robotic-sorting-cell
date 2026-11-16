# Architecture

```mermaid
flowchart LR
    subgraph Webots["Webots (simulation)"]
        CONV[conveyor_controller<br/>belt + photo eyes]
        CAM[vision_camera<br/>JPEG stream]
        SUP[cell_supervisor<br/>parts, stats, robot stub]
        LID[safety_scanner<br/>LiDAR - stage 6]
        UR[ur5e_controller<br/>robot - stage 5]
    end
    VIS[vision service<br/>YOLO11n, CPU]
    BR[bridge<br/>ZeroMQ <-> OPC UA]
    PLC[CODESYS PLC<br/>all control + safety decisions]
    WEB[web panel - stage 7]

    CONV -- conveyor.state --> BR
    SUP -- robot.state / sim.stats --> BR
    BR -- cmd.conveyor / cmd.robot --> CONV
    BR -- cmd.robot --> SUP
    CAM -- frames --> VIS
    BR -- cmd.inspect --> VIS
    VIS -- vision.result / heartbeat --> BR
    BR <-- OPC UA, Basic256Sha256 --> PLC
    BR -. plc.status .-> WEB
    CAM -. frames .-> WEB
```

## Processes

| Process | Started by | Role |
|---|---|---|
| Webots controllers | Webots world | Simulated devices. Each controller executes commands and reports its sensors; none of them makes decisions |
| `ai/vision_service.py` | `run_cell.py` | Runs YOLO on the newest frame when asked. It only reports class and confidence |
| `bridge/main.py` | `run_cell.py` | One OPC UA session with heartbeat, data quality and reconnect, and the signal mapping |
| CODESYS Control Win | Windows service | State machine, sorting, safety and alarms |

## Design decisions

* **Transport between the processes:** ZeroMQ PUB/SUB, because the Webots
  controllers must never block. A controller polls once per simulation step.
  States are re-sent periodically, so a lost message is harmless.
* **One OPC UA client:** the bridge is the only OPC UA client. It owns the
  heartbeat, and the PLC sees one clear communication partner.
* **Vision as a separate process:** the PLC supervises it with its own
  heartbeat (alarm 4). A crash or slow inference never blocks the bridge or
  the simulation.
* **Fail-safe chain:** each layer falls back to a safe state on its own.
  * No command for 0.5 s → Webots stops the belt.
  * PLC data not Good → the bridge sends stop commands.
  * No bridge heartbeat for 1 s → the PLC goes to Fault.
  * No vision result → the PLC rejects the part.
* **Timing:** Webots runs in real-time mode because the PLC runs on wall-clock
  time.
