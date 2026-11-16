(* Cell status for the bridge and the web panel (all written by the PLC). *)
TYPE ST_CellStatus :
STRUCT
    State           : INT;          (* c_STATE_* *)
    StateText       : STRING(20);
    ReadyToStart    : BOOL;         (* Start would be accepted now *)
    PlcHeartbeat    : DINT;         (* +1 every PLC cycle *)
    ActiveAlarms    : INT;          (* latched alarms *)
    UnackedAlarms   : INT;
    HighestPriority : INT;          (* 0 = no alarm, 1 = highest *)
END_STRUCT
END_TYPE
