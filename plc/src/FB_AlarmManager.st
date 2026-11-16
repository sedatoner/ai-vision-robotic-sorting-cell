(* =====================================================================
   FB_AlarmManager - latched, acknowledgeable, prioritised alarms
   ---------------------------------------------------------------------
   Per alarm:
   * the cause (i_Conditions[i]) latches the alarm,
   * a new occurrence needs a new acknowledgement,
   * Reset acknowledges all latched alarms,
   * an alarm clears when it is acknowledged AND its cause is gone.
   So an alarm whose cause is still present stays visible after Reset.
   Priorities come from c_ALARM_PRIORITY (1 = highest).
   ===================================================================== *)
FUNCTION_BLOCK FB_AlarmManager
VAR_INPUT
    i_Conditions    : ARRAY[1..6] OF BOOL;      (* 1..c_ALARM_COUNT *)
    i_Reset         : BOOL;
END_VAR
VAR_IN_OUT
    io_Alarms       : ARRAY[1..6] OF ST_Alarm;  (* usually Cell.Alarms *)
END_VAR
VAR_OUTPUT
    o_AnyLatched    : BOOL;
    o_LatchedCount  : INT;
    o_UnackedCount  : INT;
    o_HighestPriority : INT;        (* 0 = none *)
END_VAR
VAR_TEMP
    v_i             : INT;
END_VAR

o_LatchedCount := 0;
o_UnackedCount := 0;
o_HighestPriority := 0;

FOR v_i := 1 TO c_ALARM_COUNT DO
    io_Alarms[v_i].Code := v_i;
    io_Alarms[v_i].Priority := c_ALARM_PRIORITY[v_i];

    IF i_Conditions[v_i] AND NOT io_Alarms[v_i].Condition THEN
        io_Alarms[v_i].Acked := FALSE;          (* new occurrence *)
    END_IF
    io_Alarms[v_i].Condition := i_Conditions[v_i];

    IF io_Alarms[v_i].Condition THEN
        io_Alarms[v_i].Latched := TRUE;
    END_IF
    IF i_Reset AND io_Alarms[v_i].Latched THEN
        io_Alarms[v_i].Acked := TRUE;
    END_IF
    IF io_Alarms[v_i].Latched AND io_Alarms[v_i].Acked AND NOT io_Alarms[v_i].Condition THEN
        io_Alarms[v_i].Latched := FALSE;
        io_Alarms[v_i].Acked := FALSE;
    END_IF

    IF io_Alarms[v_i].Latched THEN
        o_LatchedCount := o_LatchedCount + 1;
        IF NOT io_Alarms[v_i].Acked THEN
            o_UnackedCount := o_UnackedCount + 1;
        END_IF
        IF o_HighestPriority = 0 OR io_Alarms[v_i].Priority < o_HighestPriority THEN
            o_HighestPriority := io_Alarms[v_i].Priority;
        END_IF
    END_IF
END_FOR

o_AnyLatched := (o_LatchedCount > 0);
END_FUNCTION_BLOCK
