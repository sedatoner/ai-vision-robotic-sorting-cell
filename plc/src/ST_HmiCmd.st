(* Operator commands from the web panel. Pulse commands are set TRUE by the
   panel and cleared by the PLC after it has read them. *)
TYPE ST_HmiCmd :
STRUCT
    Start           : BOOL;         (* pulse *)
    Stop            : BOOL;         (* pulse *)
    Reset           : BOOL;         (* pulse: acknowledge alarms + reset *)
    ManualMode      : BOOL;         (* switch *)
    JogConveyor     : BOOL;         (* hold, Manual only *)
    ManualPick      : BOOL;         (* pulse, Manual only *)
END_STRUCT
END_TYPE
