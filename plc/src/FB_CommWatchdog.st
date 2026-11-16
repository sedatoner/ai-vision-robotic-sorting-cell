(* =====================================================================
   FB_CommWatchdog - heartbeat supervision
   ---------------------------------------------------------------------
   The partner (OPC UA bridge, vision service) increments a counter.
   If the counter does not change for i_Timeout, o_Ok goes FALSE.
   o_Ok is FALSE until the first change is seen (fail-safe at start-up).
   ===================================================================== *)
FUNCTION_BLOCK FB_CommWatchdog
VAR_INPUT
    i_Counter       : DINT;         (* heartbeat counter of the partner *)
    i_Timeout       : TIME;
END_VAR
VAR_OUTPUT
    o_Ok            : BOOL;
END_VAR
VAR
    s_LastCounter   : DINT;
    s_SeenOnce      : BOOL;
    s_Timer         : TON;
END_VAR

IF i_Counter <> s_LastCounter THEN
    s_LastCounter := i_Counter;
    s_SeenOnce := TRUE;
    s_Timer(IN := FALSE);           (* restart the timeout *)
END_IF

s_Timer(IN := TRUE, PT := i_Timeout);
o_Ok := s_SeenOnce AND NOT s_Timer.Q;
END_FUNCTION_BLOCK
