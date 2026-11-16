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
