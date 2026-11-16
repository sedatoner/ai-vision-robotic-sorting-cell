(* =====================================================================
   FB_PartTracking - FIFO of decisions between camera and robot
   ---------------------------------------------------------------------
   Parts keep their order on the belt, so a FIFO is enough:
   * a new vision result (ResultId changed) pushes the part's decision,
   * a part leaving the camera photo eye without any result pushes NOK
     (fail-safe) and counts o_MissingResults,
   * a part arriving at the pick photo eye pops the oldest decision;
     NOK (or an empty queue = unknown part) sets o_NokAtPick,
   * i_PickDone (robot finished) clears o_NokAtPick.
   Pick-eye edges while a NOK part is held at the eye or the robot is
   active are ignored (counted in o_IgnoredPickEdges): no new part can
   arrive then, because the belt is stopped. Without this, a part that
   flickers in the beam while the robot grips it would pop the next
   part's decision and shift the whole FIFO by one.
   Only one result is accepted per part (between two camera edges).
   ===================================================================== *)
FUNCTION_BLOCK FB_PartTracking
VAR_INPUT
    i_PeCamera      : BOOL;         (* photo eye at the camera *)
    i_PePick        : BOOL;         (* photo eye at the pick position *)
    i_ResultId      : DINT;         (* incremented by the bridge per result *)
    i_ResultIsNok   : BOOL;         (* decision for the current result *)
    i_PickDone      : BOOL;         (* robot removed the NOK part *)
    i_PickActive    : BOOL;         (* robot pick sequence running *)
END_VAR
VAR_OUTPUT
    o_NokAtPick     : BOOL;         (* NOK part waiting at the pick position *)
    o_QueueCount    : INT;
    o_OkCount       : DINT;
    o_NokCount      : DINT;
    o_MissingResults: DINT;
    o_Overflow      : BOOL;         (* more parts than c_QUEUE_SIZE *)
    o_IgnoredPickEdges : DINT;      (* pick-eye edges ignored during a pick *)
END_VAR
VAR
    s_Queue         : ARRAY[0..15] OF BOOL;     (* 0..c_QUEUE_SIZE-1, TRUE = NOK *)
    s_Head          : INT;
    s_Count         : INT;
    s_LastResultId  : DINT;
    s_ResultSeen    : BOOL;         (* result received for the part at the camera *)
    s_CameraFall    : F_TRIG;
    s_PickRise      : R_TRIG;
END_VAR
VAR_TEMP
    v_Push          : BOOL;
    v_PushNok       : BOOL;
    v_PopNok        : BOOL;
END_VAR

(* 1. New vision result -> decision for the part under the camera *)
v_Push := FALSE;
IF i_ResultId <> s_LastResultId THEN
    s_LastResultId := i_ResultId;
    IF NOT s_ResultSeen THEN
        v_Push := TRUE;
        v_PushNok := i_ResultIsNok;
        s_ResultSeen := TRUE;
    END_IF
END_IF

(* 2. Part left the camera: no result -> reject it (fail-safe) *)
s_CameraFall(CLK := i_PeCamera);
IF s_CameraFall.Q THEN
    IF NOT s_ResultSeen THEN
        v_Push := TRUE;
        v_PushNok := TRUE;
        o_MissingResults := o_MissingResults + 1;
    END_IF
    s_ResultSeen := FALSE;
END_IF

IF v_Push THEN
    IF s_Count < c_QUEUE_SIZE THEN
        s_Queue[(s_Head + s_Count) MOD c_QUEUE_SIZE] := v_PushNok;
        s_Count := s_Count + 1;
    ELSE
        o_Overflow := TRUE;
    END_IF
    IF v_PushNok THEN
        o_NokCount := o_NokCount + 1;
    ELSE
        o_OkCount := o_OkCount + 1;
    END_IF
END_IF

(* 3. Part at the pick position -> oldest decision *)
s_PickRise(CLK := i_PePick);
IF s_PickRise.Q AND (o_NokAtPick OR i_PickActive) THEN
    o_IgnoredPickEdges := o_IgnoredPickEdges + 1;
ELSIF s_PickRise.Q THEN
    IF s_Count > 0 THEN
        v_PopNok := s_Queue[s_Head];
        s_Head := (s_Head + 1) MOD c_QUEUE_SIZE;
        s_Count := s_Count - 1;
    ELSE
        v_PopNok := TRUE;           (* unknown part: reject *)
    END_IF
    IF v_PopNok THEN
        o_NokAtPick := TRUE;
    END_IF
END_IF

IF i_PickDone THEN
    o_NokAtPick := FALSE;
END_IF

o_QueueCount := s_Count;
END_FUNCTION_BLOCK
