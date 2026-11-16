(* Conveyor signals. In = written by the bridge, Out = written by the PLC. *)
TYPE ST_ConveyorIO :
STRUCT
    PhotoEyeCamera  : BOOL;         (* In:  part under the camera *)
    PhotoEyePick    : BOOL;         (* In:  part at the robot pick position *)
    Run             : BOOL;         (* Out: belt motor on *)
    SpeedPercent    : REAL;         (* Out: belt speed, % of nominal *)
END_STRUCT
END_TYPE
