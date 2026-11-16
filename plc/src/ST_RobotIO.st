(* Robot handshake: PickCmd stays TRUE until Done; the robot drops Done
   after PickCmd went FALSE. *)
TYPE ST_RobotIO :
STRUCT
    PickCmd         : BOOL;         (* Out: pick the part at the pick position *)
    SpeedFactor     : REAL;         (* Out: 0..1 of the programmed speed *)
    Busy            : BOOL;         (* In:  robot is moving *)
    Done            : BOOL;         (* In:  part placed in the reject bin *)
    Error           : BOOL;         (* In:  robot reports an error *)
    PickCount       : DINT;         (* Out: completed picks *)
END_STRUCT
END_TYPE
