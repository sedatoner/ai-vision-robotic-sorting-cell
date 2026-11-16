(* Vision result handshake: the bridge writes ResultClass and ResultConfidence,
   then increments ResultId. One new ResultId = one inspected part. *)
TYPE ST_VisionIO :
STRUCT
    ResultClass      : INT := -1;   (* In:  -1 none, 0 ok, 1 scratch, 2 color, 3 missing_pin *)
    ResultConfidence : REAL;        (* In:  0..1 *)
    ResultId         : DINT;        (* In:  incremented after each new result *)
    Heartbeat        : DINT;        (* In:  vision service alive counter *)
    ServiceOk        : BOOL;        (* Out: vision heartbeat within timeout *)
    LastDecision     : INT;         (* Out: 0 none, 1 OK, 2 NOK *)
    OkCount          : DINT;        (* Out: parts classified OK *)
    NokCount         : DINT;        (* Out: parts classified NOK *)
    QueueCount       : INT;         (* Out: parts between camera and robot *)
    MissingResults   : DINT;        (* Out: parts that passed the camera without a result *)
    IgnoredPickEdges : DINT;        (* Out: pick-eye edges ignored during a pick *)
END_STRUCT
END_TYPE
