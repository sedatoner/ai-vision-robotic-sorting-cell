(* =====================================================================
   FB_RobotInterface - pick handshake with the robot
   ---------------------------------------------------------------------
   Sequence:  IDLE --request--> WAIT_DONE (PickCmd = TRUE)
              --Done--> WAIT_RELEASE (PickCmd = FALSE)
              --Done = FALSE--> IDLE + o_PickDone pulse
   A pick that is not finished within i_Timeout, or a robot error, sets
   o_Fault (pulse) and aborts. Losing i_Enable before Done aborts too;
   after Done the sequence always completes, so a removed part is never
   picked twice.
   ===================================================================== *)
FUNCTION_BLOCK FB_RobotInterface
VAR_INPUT
    i_Enable        : BOOL;         (* state allows robot motion *)
    i_Request       : BOOL;         (* part to pick at the pick position *)
    i_Busy          : BOOL;
    i_Done          : BOOL;
    i_Error         : BOOL;
    i_Timeout       : TIME;
END_VAR
VAR_OUTPUT
    o_PickCmd       : BOOL;
    o_Active        : BOOL;         (* sequence running: belt must not move *)
    o_PickDone      : BOOL;         (* pulse: part removed *)
    o_Fault         : BOOL;         (* pulse: timeout or robot error *)
END_VAR
VAR
    s_Step          : INT;
    s_Timer         : TON;
END_VAR
VAR CONSTANT
    c_STEP_IDLE         : INT := 0;
    c_STEP_WAIT_DONE    : INT := 10;
    c_STEP_WAIT_RELEASE : INT := 20;
END_VAR

o_PickDone := FALSE;
o_Fault := FALSE;

IF NOT i_Enable AND s_Step = c_STEP_WAIT_DONE THEN
    s_Step := c_STEP_IDLE;          (* abort: part is still on the belt *)
END_IF

CASE s_Step OF
    c_STEP_IDLE:
        IF i_Enable AND i_Request AND NOT i_Busy AND NOT i_Done THEN
            s_Step := c_STEP_WAIT_DONE;
        END_IF

    c_STEP_WAIT_DONE:
        IF i_Done THEN
            s_Step := c_STEP_WAIT_RELEASE;
        END_IF

    c_STEP_WAIT_RELEASE:
        IF NOT i_Done THEN
            o_PickDone := TRUE;
            s_Step := c_STEP_IDLE;
        END_IF
END_CASE

s_Timer(IN := (s_Step <> c_STEP_IDLE), PT := i_Timeout);
IF s_Timer.Q OR (i_Error AND s_Step <> c_STEP_IDLE) THEN
    o_Fault := TRUE;
    s_Step := c_STEP_IDLE;
    s_Timer(IN := FALSE);
END_IF

o_PickCmd := (s_Step = c_STEP_WAIT_DONE);
o_Active := (s_Step <> c_STEP_IDLE);
END_FUNCTION_BLOCK
