# OPC UA Tag List

All tags are published from the CODESYS GVL `Cell` (`plc/src/Cell.st`) by the
Symbol Configuration.

* **Server:** `opc.tcp://127.0.0.1:4840`, SecurityPolicy *Basic256Sha256*, mode *Sign & Encrypt*,
  user name + password. See the security note at the end.
* **Node ids:** `ns=4;s=|var|CODESYS Control Win V3 x64.Application.Cell.<Group>.<Signal>`.
  The namespace index is resolved at runtime from the namespace URI, so the bridge does not
  hard-code `4`.
* **Short names:** this document and `config.yaml` use the short form `Cell.<Group>.<Signal>`.

**Direction** is seen from the PLC:

* **In:** written by the bridge or the web panel, read by the PLC.
* **Out:** written by the PLC, read by the others.

## Cell.Conveyor

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Conveyor.PhotoEyeCamera` | BOOL | In | Part under the camera (Webots `pe_camera`) |
| `Cell.Conveyor.PhotoEyePick` | BOOL | In | Part at the robot pick position (Webots `pe_pick`) |
| `Cell.Conveyor.Run` | BOOL | Out | Belt motor on |
| `Cell.Conveyor.SpeedPercent` | REAL | Out | Belt speed in % of nominal (100 / 30 / 0) |

## Cell.Vision

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Vision.ResultClass` | INT | In | -1 none, 0 ok, 1 scratch, 2 color, 3 missing_pin |
| `Cell.Vision.ResultConfidence` | REAL | In | 0..1 |
| `Cell.Vision.ResultId` | DINT | In | Incremented **after** class and confidence are written. 1 increment = 1 part |
| `Cell.Vision.Heartbeat` | DINT | In | Vision service alive counter. Timeout: 2 s |
| `Cell.Vision.ServiceOk` | BOOL | Out | Vision heartbeat within timeout |
| `Cell.Vision.LastDecision` | INT | Out | 0 none, 1 OK, 2 NOK. Fail-safe rule: OK only if ok-confidence ≥ 0.90 |
| `Cell.Vision.OkCount` | DINT | Out | Parts classified OK |
| `Cell.Vision.NokCount` | DINT | Out | Parts classified NOK |
| `Cell.Vision.QueueCount` | INT | Out | Parts between the camera and the robot |
| `Cell.Vision.MissingResults` | DINT | Out | Parts that passed the camera without a result (rejected) |
| `Cell.Vision.IgnoredPickEdges` | DINT | Out | Pick photo eye edges ignored while a part is held for the robot (diagnostics) |

## Cell.Robot

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Robot.PickCmd` | BOOL | Out | Pick the part at the pick position. Stays TRUE until `Done` |
| `Cell.Robot.SpeedFactor` | REAL | Out | 1.0 normal, 0.3 warning field, 0.0 stop or robot not enabled (Idle, Fault, after Reset until Start) |
| `Cell.Robot.Busy` | BOOL | In | Robot moving |
| `Cell.Robot.Done` | BOOL | In | Part placed in the reject bin. Reset after `PickCmd` = FALSE |
| `Cell.Robot.Error` | BOOL | In | Robot error |
| `Cell.Robot.PickCount` | DINT | Out | Completed picks |

## Cell.Safety

Safety inputs are **TRUE = safe**. A lost or default value means "not safe".

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Safety.EStopOk` | BOOL | In | E-Stop not pressed |
| `Cell.Safety.WarnFieldFree` | BOOL | In | LiDAR warning field free |
| `Cell.Safety.ProtFieldFree` | BOOL | In | LiDAR protective (danger) field free |
| `Cell.Safety.LidarOk` | BOOL | In | Scanner healthy |
| `Cell.Safety.Zone` | INT | Out | 0 clear, 1 warning, 2 danger, 3 fault |
| `Cell.Safety.SpeedFactor` | REAL | Out | 1.0 / 0.3 / 0.0 |
| `Cell.Safety.ProtectiveStop` | BOOL | Out | Latched until the field is free and Reset is pressed |

## Cell.Hmi

Written by the web panel through the bridge.

**Pulse** commands are set TRUE by the panel and **cleared by the PLC** after
the PLC has read them.

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Hmi.Start` | BOOL | In | Pulse |
| `Cell.Hmi.Stop` | BOOL | In | Pulse, controlled stop → Paused |
| `Cell.Hmi.Reset` | BOOL | In | Pulse, acknowledges alarms and resets Fault / EStop / protective stop |
| `Cell.Hmi.ManualMode` | BOOL | In | Switch (from Idle or Paused) |
| `Cell.Hmi.JogConveyor` | BOOL | In | Hold, Manual only, 30 % speed |
| `Cell.Hmi.ManualPick` | BOOL | In | Pulse, Manual only |

## Cell.Status

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Status.State` | INT | Out | 0 Idle, 1 Running, 2 Paused, 3 Fault, 4 Manual, 5 EStop |
| `Cell.Status.StateText` | STRING(20) | Out | State name |
| `Cell.Status.ReadyToStart` | BOOL | Out | Start would be accepted now |
| `Cell.Status.PlcHeartbeat` | DINT | Out | +1 every PLC cycle. The bridge uses it for Good/Stale/Bad quality |
| `Cell.Status.ActiveAlarms` | INT | Out | Latched alarms |
| `Cell.Status.UnackedAlarms` | INT | Out | Not yet acknowledged |
| `Cell.Status.HighestPriority` | INT | Out | 0 none, 1 highest |

## Cell.Comm

| Tag | Type | Dir | Description |
|---|---|---|---|
| `Cell.Comm.BridgeHeartbeat` | DINT | In | Incremented by the bridge every 100 ms. Timeout: 1 s |
| `Cell.Comm.BridgeOk` | BOOL | Out | Bridge heartbeat within timeout |

## Cell.Alarms[1..6]

Each alarm is an `ST_Alarm` with the fields `Code`, `Priority`, `Condition`,
`Latched` and `Acked`. See [alarm_list.md](alarm_list.md).

## Security note

* **Why the channel is encrypted:** the first plan was SecurityPolicy *None*
  on localhost. However, CODESYS SP22 offers no user login without a server
  certificate, and once a certificate exists it only offers signed and
  encrypted channels.
* **How it works now:**
  * The server uses a self-signed certificate created in the CODESYS
    Security Screen.
  * The Python client creates its own self-signed certificate in
    `bridge/certs/` on the first connect. That folder is not in git.
  * The client certificate was trusted once in CODESYS (moved from
    *Quarantined* to *Trusted*).
  * The password is read from an environment variable and never stored in
    the repository.
* **Address:** the endpoint is `127.0.0.1`, not `localhost`. Windows resolves
  `localhost` to IPv6 `::1` first, and on this PC the OPC Foundation Local
  Discovery Server listens there on port 4840.
* **In a real plant:**
  * certificates come from a CA (GDS),
  * the bridge and the HMI use separate users with minimal rights,
  * the OPC UA server is reachable only from the control network.
