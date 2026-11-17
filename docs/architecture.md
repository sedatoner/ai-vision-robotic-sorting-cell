# Architecture

```mermaid
flowchart LR
    subgraph Webots["Webots (simulation)"]
        CONV[conveyor_controller<br/>belt + photo eyes]
        CAM[vision_camera<br/>JPEG stream]
        SUP[cell_supervisor<br/>parts, stats]
        LID[safety_scanner<br/>LiDAR field evaluation]
        UR[ur5e_controller<br/>pick program, IK,<br/>pick camera]
    end
    VIS[vision service<br/>YOLO11n, CPU]
    BR[bridge<br/>ZeroMQ <-> OPC UA]
    PLC[CODESYS PLC<br/>all control + safety decisions]
    WEB[web panel<br/>FastAPI + WebSocket]

    CONV -- conveyor.state --> BR
    SUP -- sim.stats --> BR
    UR -- robot.state --> BR
    LID -- safety.state --> BR
    BR -- cmd.conveyor / cmd.robot --> CONV
    BR -- cmd.robot --> UR
    CAM -- frames --> VIS
    BR -- cmd.inspect --> VIS
    VIS -- vision.result / heartbeat --> BR
    BR <-- OPC UA, Basic256Sha256 --> PLC
    BR -- plc.status --> WEB
    WEB -- hmi.cmd --> BR
    CAM -- frames --> WEB
```

## Processes

| Process | Started by | Role |
|---|---|---|
| Webots controllers | Webots world | Simulated devices. Each controller executes commands and reports its sensors; none of them makes decisions |
| `ai/vision_service.py` | `run_cell.py` | Runs YOLO on the newest frame when asked. It only reports class and confidence |
| `bridge/main.py` | `run_cell.py` | One OPC UA session with heartbeat, data quality and reconnect, and the signal mapping |
| `web/app.py` | `run_cell.py` | Web panel at http://127.0.0.1:8000. It displays data and forwards button clicks. No OPC UA connection |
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

## Robot (stage 5)

The PLC decides *when* a part is picked (`Cell.Robot.PickCmd`); the robot
program decides *how*, like a real robot controller. `ur5e_controller` is thin
Webots glue around three pure modules in `webots/lib`, each unit tested:

| Module | Role |
|---|---|
| `pick_program.py` | Handshake (PickCmd → Busy → Done / Error) and step sequence: locate → approach → descend → grasp → lift → transfer → release → return |
| `arm_motion.py` | `move_joint` (movej) and `move_linear` (movel) with a cosine speed profile. The PLC speed factor scales the path speed; 0 freezes the arm on its path |
| `ur5e_kinematics.py` | Forward kinematics from the UR5e.proto geometry and a geometric IK for a vertical tool: pan angle + planar 2-link arm + wrist keeps the tool down |
| `part_locator.py` | Pick camera: brightness threshold → contour centroid → ray / plane intersection at the part's top face |

* **Eye-in-hand pick camera.** The camera sits beside the suction tool, and the
  home pose holds it above the pick position. Its pose comes from the same
  forward kinematics as the tool, so camera and tool share one calibration.
  The Webots camera has to belong to the robot that reads it. A fixed camera
  would need one more controller process.
* **Why the robot looks again.** Parts arrive with ±4 cm lateral offset and any
  yaw, but the vacuum tolerance is 1.5 cm. Measuring at the pick position
  avoids carrying coordinates from the inspection camera through a FIFO.
* **Aborts.** When PickCmd drops before the part is held, the arm retracts
  straight up and the part stays on the belt, as the PLC assumes. When the
  part is already held, the arm finishes placing it, and the next PickCmd for
  that part gets Done at once.
* **Fail-safe.** No fresh `cmd.robot` → speed factor 0 → the arm freezes.
  The robot also only homes after start-up once the PLC allows motion.
* **Cycle time.** About 4.2 s at 100 %, about 14 s at 30 % (LiDAR warning zone).
  The PLC pick timeout is 15 s at full speed and 40 s at reduced speed (stage 6).
* **Part tracking during a pick (fix after the first robot test).** In the
  first robot test the next OK part was sorted out. Two causes were found and
  fixed. (1) The pick photo eye can flicker while the robot grips the part
  that sits just inside the beam. Every extra rising edge popped the next
  part's decision and shifted the FIFO by one. `FB_PartTracking` now ignores
  pick-eye edges while a part is held or the robot is active, and counts them
  in `Cell.Vision.IgnoredPickEdges`. (2) The joint move to a low place pose
  dipped to belt height downstream of the pick point. A unit test now checks
  the clearance over the belt.

## LiDAR safety (stage 6)

* **Scanner = fields only.** `safety_scanner` evaluates two rectangular fields
  (`webots/lib/safety_fields.py`) and sends only *warning free*, *protective
  free* and *scanner ok*, like the OSSD outputs of a real safety scanner.
  Slowing down, stopping, latching and Reset + Start all happen in the PLC
  (`FB_LidarSafety`, state machine).
* **Robustness.** A field needs at least 2 rays to count as occupied, so one
  stray reading cannot stop the line. Release is delayed by 0.5 s, so the
  gaps between a walking person's legs do not make the field flicker.
* **Fail-safe.** An invalid scan means `lidar_ok = FALSE` and no field free.
  A silent scanner means no fresh `safety.state`, and the bridge reports the
  fields as occupied.
* **No unexpected restart of the robot.** `Cell.Robot.SpeedFactor` is 0
  whenever the robot is not enabled. After a protective stop and Reset, the
  arm stays frozen until Start.
* **Pick timeout at reduced speed.** 15 s at full speed, 40 s while the speed
  factor is below 1. A pick takes about 13 s at 30 %.
* **Note.** In a real cell the fields and the stop would run on a safety PLC
  or the scanner's OSSDs (PL d). Here they are modelled in the standard PLC.

## Web panel (stage 7)

| Part | Role |
|---|---|
| `web/app.py` | FastAPI app. One background thread receives ZeroMQ: `plc.status` from the bridge and camera frames. It serves `/video.mjpg`, `/inspection.jpg`, `/api/layout`, `POST /api/command` and the `/ws` WebSocket |
| `web/panel_state.py` | View model (unit tested). It decides what may be shown |
| `web/frames.py` | Frame ring buffer and YOLO box drawing |
| `web/static/` | Plain HTML/CSS/JS, no framework |

* **Commands through the bridge.** The bridge stays the only OPC UA client. A
  click becomes `hmi.cmd` → bridge → `Cell.Hmi.*` pulse. The bridge drops
  clicks older than 1 s and clicks from before a reconnect, so a click made
  during an outage can never start the cell later. The virtual E-Stop is held
  in the bridge and written as `Cell.Safety.EStopOk`. It is a demo control,
  not a safety function.
* **No stale data (requirement 6).** No `plc.status` for 1 s → quality Bad,
  and every value is blanked. Bridge quality Stale/Bad → the PLC values are
  blanked and a banner says why. No camera frame for 1 s → *NO SIGNAL* over
  the video.
* **Camera.** The live view is an MJPEG stream in a plain `<img>`. The *last
  inspection* view shows the exact frame that YOLO saw (`frame_seq`) with its
  boxes. Boxes on the live view would lag behind the moving part.
* **HMI style.** Grey surfaces. Colour is used only for states that need
  attention (ISA-101 idea).
* **LiDAR plan view.** SVG in world metres: belt, robot, bin, both fields
  (filled when occupied) and the scan points sent by `safety_scanner`.
* **Localhost only.** The panel has Start/Reset buttons and no login, so it
  binds to 127.0.0.1.
