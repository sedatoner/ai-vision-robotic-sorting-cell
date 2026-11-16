(* Safety signals. Inputs are TRUE = safe (like OSSD outputs or NC contacts),
   so a lost or default value (FALSE) always means "not safe". *)
TYPE ST_SafetyIO :
STRUCT
    EStopOk         : BOOL;         (* In:  E-Stop not pressed *)
    WarnFieldFree   : BOOL;         (* In:  LiDAR warning field free *)
    ProtFieldFree   : BOOL;         (* In:  LiDAR protective field free *)
    LidarOk         : BOOL;         (* In:  scanner healthy *)
    Zone            : INT;          (* Out: 0 clear, 1 warning, 2 danger, 3 fault *)
    SpeedFactor     : REAL;         (* Out: 1.0, 0.3 (warning) or 0.0 (stop) *)
    ProtectiveStop  : BOOL;         (* Out: latched until field free + Reset *)
END_STRUCT
END_TYPE
