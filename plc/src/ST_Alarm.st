(* One alarm. Latched while the cause is present or not yet acknowledged. *)
TYPE ST_Alarm :
STRUCT
    Code            : INT;          (* = index, see docs/alarm_list.md *)
    Priority        : INT;          (* 1 = highest *)
    Condition       : BOOL;         (* cause present now *)
    Latched         : BOOL;         (* alarm active (shown on the panel) *)
    Acked           : BOOL;         (* acknowledged by Reset *)
END_STRUCT
END_TYPE
