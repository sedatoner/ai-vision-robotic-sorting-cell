(* =====================================================================
   FB_CellStateMachine - operating states of the cell
   ---------------------------------------------------------------------
   Idle    --Start (ready)-->  Running   --Stop-->  Paused
   Paused  --Start (ready)-->  Running   --Reset--> Idle
   Idle/Paused --ManualMode--> Manual    --ManualMode off--> Idle
   any     --latched alarm-->  Fault     --Reset (all alarms cleared)--> Idle
   any     --E-Stop------->    EStop     --Reset (E-Stop released, alarms cleared)--> Idle
   Fault and EStop always end in Idle: a new Start is required, the cell
   never restarts by itself. diagram: docs/state_diagram.md
   ===================================================================== *)
FUNCTION_BLOCK FB_CellStateMachine
VAR_INPUT
    i_Start         : BOOL;         (* pulse *)
    i_Stop          : BOOL;         (* pulse *)
    i_Reset         : BOOL;         (* pulse *)
    i_ManualMode    : BOOL;
    i_EStopOk       : BOOL;
    i_AlarmLatched  : BOOL;
    i_StartPermissive : BOOL;       (* comm, vision and LiDAR ready *)
END_VAR
VAR_OUTPUT
    o_State         : INT;
    o_StateText     : STRING(20);
    o_ReadyToStart  : BOOL;
END_VAR
VAR
    s_State         : INT := c_STATE_IDLE;
END_VAR
VAR_TEMP
    v_Ready         : BOOL;
END_VAR

v_Ready := i_StartPermissive AND i_EStopOk AND NOT i_AlarmLatched;

(* Highest precedence: E-Stop, then faults *)
IF NOT i_EStopOk THEN
    s_State := c_STATE_ESTOP;
ELSIF i_AlarmLatched AND s_State <> c_STATE_ESTOP THEN
    s_State := c_STATE_FAULT;
END_IF

CASE s_State OF
    c_STATE_IDLE:
        IF i_ManualMode THEN
            s_State := c_STATE_MANUAL;
        ELSIF i_Start AND v_Ready THEN
            s_State := c_STATE_RUNNING;
        END_IF

    c_STATE_RUNNING:
        IF i_Stop THEN
            s_State := c_STATE_PAUSED;
        END_IF

    c_STATE_PAUSED:
        IF i_ManualMode THEN
            s_State := c_STATE_MANUAL;
        ELSIF i_Start AND v_Ready THEN
            s_State := c_STATE_RUNNING;
        ELSIF i_Reset THEN
            s_State := c_STATE_IDLE;
        END_IF

    c_STATE_MANUAL:
        IF NOT i_ManualMode THEN
            s_State := c_STATE_IDLE;
        END_IF

    c_STATE_FAULT:
        IF i_Reset AND NOT i_AlarmLatched THEN
            s_State := c_STATE_IDLE;
        END_IF

    c_STATE_ESTOP:
        IF i_Reset AND i_EStopOk AND NOT i_AlarmLatched THEN
            s_State := c_STATE_IDLE;
        END_IF
END_CASE

o_State := s_State;
o_ReadyToStart := v_Ready AND NOT i_ManualMode
                  AND (s_State = c_STATE_IDLE OR s_State = c_STATE_PAUSED);

CASE s_State OF
    c_STATE_IDLE:    o_StateText := 'Idle';
    c_STATE_RUNNING: o_StateText := 'Running';
    c_STATE_PAUSED:  o_StateText := 'Paused';
    c_STATE_FAULT:   o_StateText := 'Fault';
    c_STATE_MANUAL:  o_StateText := 'Manual';
    c_STATE_ESTOP:   o_StateText := 'EStop';
ELSE
    o_StateText := 'Unknown';
END_CASE
END_FUNCTION_BLOCK
