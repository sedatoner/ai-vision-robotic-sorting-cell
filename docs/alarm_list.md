# Alarm List

The alarms are implemented in `FB_AlarmManager` and published as `Cell.Alarms[1..6]`.

## Behaviour

* **Latched:** the cause sets the alarm. The alarm stays active even if the
  cause disappears, until it is acknowledged.
* **Acknowledged:** **Reset** acknowledges all active alarms. An alarm clears
  when it is acknowledged *and* its cause is gone. If the cause is still
  present after Reset, the alarm stays visible as "acknowledged".
* **Repeat:** a new occurrence of the same alarm needs a new acknowledgement.
* **Effect:** any active alarm puts the cell into **Fault** (E-Stop: **EStop**).
  The cell leaves Fault/EStop only with Reset after every alarm has cleared,
  and it then goes to **Idle**. **Start** is always needed to run again.
* **Priority:** 1 = highest. The panel sorts by priority, and
  `Cell.Status.HighestPriority` gives the most severe active alarm.

## Alarms

| # | Alarm | Priority | Cause (PLC) | Typical remedy |
|---|---|---|---|---|
| 1 | E-Stop | 1 | `Cell.Safety.EStopOk` = FALSE | Release the E-Stop, Reset, Start |
| 2 | LiDAR fault | 1 | `Cell.Safety.LidarOk` = FALSE (bridge connected) | Check the scanner / bridge, Reset |
| 3 | OPC UA bridge communication lost | 2 | `Cell.Comm.BridgeHeartbeat` unchanged for 1 s | Restart the bridge, Reset |
| 4 | Camera / vision communication lost | 2 | `Cell.Vision.Heartbeat` unchanged for 2 s | Restart the vision service, Reset |
| 5 | Robot timeout / error | 2 | Pick not finished within 15 s (40 s while the speed is reduced), or `Cell.Robot.Error` | Check the robot, Reset |
| 6 | Protective stop | 3 | Person in the LiDAR protective field | Leave the field, Reset, Start |

## Notes

* **Bridge timeout (#3):** when the bridge heartbeat times out, every other
  input from the bridge is treated as stale. The LiDAR fields count as
  occupied, so nothing moves. Alarms #2, #5 and #6 are not raised from stale
  data.
* **Start-up:** right after the PLC starts, alarms #3 and #4 are active,
  because no heartbeat has been received yet. Once the bridge and the vision
  service are running, press **Reset** once.
* **Missing vision result:** a part that passes the camera without a result is
  rejected (NOK) and counted in `Cell.Vision.MissingResults`. This is a
  quality reaction, not an alarm.
