(* Bridge connection supervision. *)
TYPE ST_CommIO :
STRUCT
    BridgeHeartbeat : DINT;         (* In:  incremented by the bridge (e.g. every 100 ms) *)
    BridgeOk        : BOOL;         (* Out: heartbeat within timeout *)
END_STRUCT
END_TYPE
