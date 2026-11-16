(* =====================================================================
   Cell - process image exchanged over OPC UA
   ---------------------------------------------------------------------
   Browse path on the server: ...Application.Cell.<Group>.<Signal>,
   e.g. Cell.Conveyor.Run. Full list: docs/tag_list.md.
   The 'symbol' attribute publishes every variable of this list in the
   Symbol Configuration (CODESYS-specific pragma).
   ===================================================================== *)
{attribute 'symbol' := 'readwrite'}
VAR_GLOBAL
    Conveyor    : ST_ConveyorIO;
    Vision      : ST_VisionIO;
    Robot       : ST_RobotIO;
    Safety      : ST_SafetyIO;
    Hmi         : ST_HmiCmd;
    Status      : ST_CellStatus;
    Comm        : ST_CommIO;
    Alarms      : ARRAY[1..6] OF ST_Alarm;      (* 1..c_ALARM_COUNT *)
END_VAR
