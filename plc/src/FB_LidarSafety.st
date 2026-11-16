(* =====================================================================
   FB_LidarSafety - speed limitation and protective stop from the LiDAR
   ---------------------------------------------------------------------
   * Warning field occupied   -> speed factor c_WARN_SPEED_FACTOR (0.3)
   * Protective field occupied or scanner fault -> protective stop
     (speed factor 0.0), LATCHED: it is only released by i_Reset while
     the field is free. Restart then still needs Start (state machine).
   * i_InputsValid = FALSE (bridge lost) -> fields are treated as
     occupied: no motion on stale data.
   Note: in a real cell this is done by a safety PLC / the scanner's
   OSSD outputs (PL d). Here it is modelled in the standard PLC.
   ===================================================================== *)
FUNCTION_BLOCK FB_LidarSafety
VAR_INPUT
    i_WarnFieldFree : BOOL;
    i_ProtFieldFree : BOOL;
    i_LidarOk       : BOOL;
    i_InputsValid   : BOOL;         (* bridge heartbeat ok *)
    i_Reset         : BOOL;         (* Reset pulse *)
END_VAR
VAR_OUTPUT
    o_SpeedFactor   : REAL;
    o_ProtectiveStop: BOOL;         (* latched *)
    o_DangerPresent : BOOL;         (* person in the protective field now *)
    o_LidarFault    : BOOL;
    o_Zone          : INT;          (* c_ZONE_* *)
END_VAR
VAR
    s_StopLatched   : BOOL;
END_VAR
VAR_TEMP
    v_Warn          : BOOL;
    v_Danger        : BOOL;
END_VAR

v_Warn := NOT (i_InputsValid AND i_WarnFieldFree);
v_Danger := NOT (i_InputsValid AND i_ProtFieldFree);
o_LidarFault := i_InputsValid AND NOT i_LidarOk;
o_DangerPresent := i_InputsValid AND NOT i_ProtFieldFree;

IF v_Danger OR o_LidarFault THEN
    s_StopLatched := TRUE;
ELSIF i_Reset THEN
    s_StopLatched := FALSE;
END_IF
o_ProtectiveStop := s_StopLatched;

IF s_StopLatched THEN
    o_SpeedFactor := 0.0;
ELSIF v_Warn THEN
    o_SpeedFactor := c_WARN_SPEED_FACTOR;
ELSE
    o_SpeedFactor := 1.0;
END_IF

IF o_LidarFault THEN
    o_Zone := c_ZONE_FAULT;
ELSIF v_Danger THEN
    o_Zone := c_ZONE_DANGER;
ELSIF v_Warn THEN
    o_Zone := c_ZONE_WARNING;
ELSE
    o_Zone := c_ZONE_CLEAR;
END_IF
END_FUNCTION_BLOCK
