# Cell State Machine

Implemented in `FB_CellStateMachine`. The state is published as
`Cell.Status.State` (INT) and `Cell.Status.StateText`.

| Value | State | Conveyor | Robot |
|---:|---|---|---|
| 0 | Idle | stopped | no new picks |
| 1 | Running | runs (100 % or 30 % in the warning field), stops for each NOK pick | picks NOK parts |
| 2 | Paused | stopped | finishes the current pick only |
| 3 | Fault | stopped | stopped (pick aborted) |
| 4 | Manual | jog only (30 %) | manual pick on command |
| 5 | EStop | stopped | stopped |

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Running: Start [ready]
    Running --> Paused: Stop
    Paused --> Running: Start [ready]
    Paused --> Idle: Reset
    Idle --> Manual: ManualMode on
    Paused --> Manual: ManualMode on
    Manual --> Idle: ManualMode off

    Idle --> Fault: alarm latched
    Running --> Fault: alarm latched
    Paused --> Fault: alarm latched
    Manual --> Fault: alarm latched
    Fault --> Idle: Reset [all alarms cleared]

    Idle --> EStop: E-Stop
    Running --> EStop: E-Stop
    Paused --> EStop: E-Stop
    Manual --> EStop: E-Stop
    Fault --> EStop: E-Stop
    EStop --> Idle: Reset [E-Stop released, alarms cleared]
```

**ready** means all of the following:

* the bridge and vision heartbeats are OK,
* there is no protective stop,
* the E-Stop is not pressed,
* there are no active alarms,
* ManualMode is off.

The value is published as `Cell.Status.ReadyToStart`.

## Sorting sequence inside Running

```mermaid
sequenceDiagram
    participant Cam as Camera photo eye + vision
    participant PLC
    participant Belt as Conveyor
    participant Rob as Robot
    Cam->>PLC: ResultClass, ResultConfidence, ResultId+1
    PLC->>PLC: OK/NOK (fail-safe rule) -> FIFO
    Note over PLC: part travels to the pick position
    Cam-->>PLC: PhotoEyePick rising edge
    PLC->>PLC: pop FIFO: NOK?
    PLC->>Belt: Run = FALSE
    PLC->>Rob: PickCmd = TRUE
    Rob->>PLC: Busy ... Done
    PLC->>Rob: PickCmd = FALSE
    Rob->>PLC: Done = FALSE
    PLC->>Belt: Run = TRUE
```

## Safety rules

* **No automatic restart:** the cell never restarts on its own. Fault, EStop
  and a protective stop always end in **Idle**, and then **Start** is needed.
* **Protective stop is latched:** the LiDAR protective stop is released only by
  **Reset while the field is free**. After that, **Start** is still needed.
* **Warning field:** this only reduces the speed (factor 0.3). Normal speed
  comes back automatically when the field is free, because the cell never
  stopped.
* **Bridge communication lost:** all bridge inputs are treated as unsafe and
  the cell goes to Fault (alarm #3).
