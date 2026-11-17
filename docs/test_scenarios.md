# Test Scenarios

## PLC (stage 3), automated over OPC UA

**Script:** `plc/tools/plc_scenario_test.py`. It acts as the bridge: it sends
the heartbeats, sets the sensors and presses the panel buttons, then checks
the PLC outputs. Webots is not needed.

| # | Scenario | Steps | Expected |
|---|---|---|---|
| 1 | Start-up | Safety inputs TRUE, heartbeats running, Reset | Idle, 0 alarms, ReadyToStart |
| 2 | Start | Start | Running, conveyor 100 % |
| 3 | Warning field | WarnFieldFree = FALSE, then TRUE | Conveyor 30 %, robot factor 0.3, Zone 1, still Running; then back to 100 % |
| 4 | NOK sorting | Color defect (0.95) at the camera, part at the pick eye, robot handshake | NokCount +1, belt stops, PickCmd, belt restarts after Done, PickCount +1 |
| 5 | OK part | ok (0.97) at the camera, part at the pick eye | Belt keeps running, no PickCmd |
| 6 | Unsure OK | ok (0.60) | Decision NOK (fail-safe rule), part is picked |
| 7 | Missing result | Part passes the camera without a vision result | MissingResults +1, part is picked |
| 8 | Protective stop | ProtFieldFree = FALSE, then TRUE, Start, Reset, Start | Fault, belt stops, Zone 2. **Stays in Fault** when the field is free. Start alone is ignored. Reset gives Idle with the belt still stopped. Only Start runs the cell |
| 9 | E-Stop | EStopOk = FALSE, then TRUE, Reset, Start | EStop, alarm 1. Stays in EStop after release. Reset + Start runs the cell |
| 10 | Bridge communication lost | Bridge heartbeat stops for > 1 s, then resumes | Fault, BridgeOk FALSE, alarm 3. Stays in Fault after recovery until Reset + Start |
| 11 | Vision communication lost | Vision heartbeat stops for > 2 s | Fault, alarm 4, ServiceOk FALSE |
| 12 | Stop / resume | Stop, Start | Paused (belt stopped), Running |
| 13 | Robot timeout (`--long`) | PickCmd without Done for 15 s | Fault, alarm 5. After Reset + Start the pick is repeated |

**Result (2026-11-16):** CODESYS Control Win V3 x64 3.5.22.40 and
asyncua over Basic256Sha256 / Sign & Encrypt. Scenarios 1–12 **PASSED**.
Scenario 13 (`--long`) was not run yet.

```
PASS  s01_startup             PASS  s07_missing_result_rejected
PASS  s02_start               PASS  s08_protective_stop
PASS  s03_warning_field       PASS  s09_estop
PASS  s04_nok_sort            PASS  s10_bridge_comm_loss
PASS  s05_ok_passes           PASS  s11_vision_comm_loss
PASS  s06_unsure_ok_rejected  PASS  s12_stop_pause
ALL SCENARIOS PASSED
```

## Bridge + vision (stage 4), Webots + PLC + `run_cell.py`

The robot and the LiDAR are stubs in this stage (`bridge.stubs` in `config.yaml`).

| # | Scenario | Steps | Expected |
|---|---|---|---|
| B1 | Start-up | PLC running, `python run_cell.py`, start the Webots world, `python plc/tools/plc_cmd.py reset start` | Bridge log `PLC data quality: Good`, PLC Running, belt moves |
| B2 | OK part | OK part passes the camera | `vision_service` log `Part n: ok 0.9x`, part runs into the OK bin, supervisor log `ok_passed` |
| B3 | NOK part | Defective part passes the camera | Belt stops at the pick photo eye, robot stub moves the part into the reject bin, belt restarts, supervisor log `nok_rejected` |
| B4 | Bridge stopped | Ctrl+C on `run_cell.py` | Webots belt stops within 0.5 s (command timeout); PLC Fault, alarm 3 |
| B5 | Vision service stopped | End only the vision process | PLC Fault, alarm 4 after 2 s; parts passing the camera are rejected (no result) |
| B6 | PLC stopped | CODESYS Debug → Stop | Bridge `PLC data quality: Stale`, belt stops |

**Smoke tests without Webots (2026-11-17):**

* Vision service with a fake camera stream: test image `img_00065` (grey colour defect) gave
  `ok 0.60`, which the PLC rejects with the 0.90 rule. A real OK part gave `ok 0.97`. The heartbeat
  was published.
* Bridge without a valid PLC login: quality `Bad`, stop commands for the belt and the robot,
  `cmd.inspect` sent on the camera photo eye edge, reconnect every 2 s.

**Result B1–B3 (2026-11-17, Webots + CODESYS + `run_cell.py`):** **PASSED**.

* 15 parts were inspected at 0.96–0.98 confidence, in 165–196 ms each on the CPU.
* Ground truth after 12 sorted parts: `ok_passed` 9, `nok_rejected` 3, `ok_rejected` 0,
  `nok_passed` 0, `lost` 0, which is **100 % sorting accuracy**.
* Stopping Webots afterwards put the PLC into Fault (alarm 4, no camera frames, so no vision
  heartbeat). This is the expected fail-safe reaction.
* B4–B6 were not run separately.

## Robot (stage 5), Webots + PLC + `run_cell.py`, `bridge.stubs.robot: false`

| # | Scenario | Steps | Expected |
|---|---|---|---|
| R1 | Homing | Start everything, `plc_cmd.py reset start` | UR5e moves from the zero pose to home (camera above the pick point), log `Robot step homing -> idle` |
| R2 | NOK pick | Defective part reaches the pick photo eye | Belt stops, log `Part located at x=… y=…`, the part is carried into the red bin, belt restarts, supervisor `nok_rejected`, `Cell.Robot.PickCount` +1 |
| R3 | OK part | OK part passes | Robot does not move, part goes to the OK bin |
| R4 | Long run | 20+ parts | Sorting accuracy 100 %, no robot alarm, no `no part found` images in `logs/pick_camera` |
| R5 | Stop during a pick | `plc_cmd.py stop` while the robot moves | PLC Paused, the robot finishes the current pick (enable is kept while active), then the belt stays stopped. The abort path (PickCmd drop) is tested with the protective stop in stage 6 |
| R6 | Bridge lost | Ctrl+C on `run_cell.py` during a pick | Arm freezes within 0.5 s, PLC Fault |

## LiDAR safety (stage 6), Webots + PLC + `run_cell.py`, `bridge.stubs.lidar: false`

Operator keys in the Webots 3D view: **1** outside (y = 3.0), **2** warning field (y = 1.8), **3** protective field (y = 1.0).

| # | Scenario | Steps | Expected |
|---|---|---|---|
| L1 | Free fields | Operator outside, `reset start` | scanner log `warning free, protective free`, PLC Running, belt 100 % |
| L2 | Warning field | Key 2 | Belt 30 %, robot 30 % (`Cell.Safety.Zone` 1); key 1 → back to 100 % automatically (no Reset needed) |
| L3 | Pick at 30 % | NOK part picked while the operator is in the warning field | Pick completes (~13 s), no robot timeout alarm |
| L4 | Protective stop | Key 3 | Belt and robot stop at once, PLC Fault, alarm 6 (protective stop) |
| L5 | No automatic restart | Key 1 after L4 | Cell stays stopped; the robot does not move |
| L6 | Reset while occupied | Key 3, `reset` | Reset refused, still Fault |
| L7 | Restart | Key 1, `reset` → robot still does not move; `start` | Running, an interrupted pick is finished or repeated, sorting stays correct |
| L8 | Scanner lost | Pause / remove the `safety_scanner` controller (or stop Webots) | Fields treated as occupied → protective stop |

**Result L1–L7 (2026-11-17, Webots + CODESYS + `run_cell.py`):** **PASSED**. The warning field
slowed the belt and the robot to 30 % and returned to 100 % by itself. A pick at 30 % finished
without a timeout. The protective field stopped the cell at once. After the operator left,
nothing restarted, and Reset alone did not move the belt or the robot. Start resumed the cell.
L8 (scanner lost) was not run separately.

## Web panel (stage 7), http://127.0.0.1:8000

| # | Scenario | Steps | Expected |
|---|---|---|---|
| W1 | Start-up | `run_cell.py`, Webots running, open the panel, **Reset**, **Start** | Data *Good*, state Running, live video, Start enabled only when ReadyToStart |
| W2 | Inspection | Parts pass the camera | *Last inspection* shows the frame with green (ok) / red (defect) boxes, counters count |
| W3 | LiDAR | Operator keys 2 / 3 | Warning / protective field filled, scan points move, zone + speed shown; protective stop → alarm #6 listed |
| W4 | Alarms | Reset with the operator still in the field | Alarm stays, marked *acknowledged · cause present* |
| W5 | E-Stop | **E-STOP** | State EStop, alarm #1; E-STOP again, Reset, Start → Running |
| W6 | Bridge lost | Stop only the bridge process (or `run_cell.py`) | Banner, every value "—", no frozen numbers |
| W7 | Camera lost | Pause Webots | *NO SIGNAL* over the live video within 1 s |

**Automated (no PLC, no Webots):** `tests/test_web.py` covers the view model, the box drawing,
command delivery to the bridge, the WebSocket and the inspection image. The panel was also checked
in a browser with fake bridge data (normal, warning field, fault with alarms, server lost).

**Result W1–W7 (2026-11-17, Webots + CODESYS + `run_cell.py`, browser):** **PASSED**.
