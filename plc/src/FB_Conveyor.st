(* =====================================================================
   FB_Conveyor - belt run command and speed
   ---------------------------------------------------------------------
   Automatic: runs while i_AutoRun and no part is held for a pick.
   Manual:    runs while i_Jog at c_MANUAL_SPEED_FACTOR.
   The safety speed factor (1.0 / 0.3 / 0.0) always limits the speed;
   0.0 stops the belt in every mode.
   ===================================================================== *)
FUNCTION_BLOCK FB_Conveyor
VAR_INPUT
    i_AutoRun       : BOOL;         (* state Running *)
    i_HoldForPick   : BOOL;         (* NOK part at the pick position / robot active *)
    i_Jog           : BOOL;         (* Manual jog *)
    i_SpeedFactor   : REAL;         (* from FB_LidarSafety *)
END_VAR
VAR_OUTPUT
    o_Run           : BOOL;
    o_SpeedPercent  : REAL;
END_VAR

IF i_SpeedFactor <= 0.0 THEN
    o_Run := FALSE;
ELSIF i_AutoRun THEN
    o_Run := NOT i_HoldForPick;
ELSE
    o_Run := i_Jog AND NOT i_HoldForPick;
END_IF

IF NOT o_Run THEN
    o_SpeedPercent := 0.0;
ELSIF i_AutoRun THEN
    o_SpeedPercent := 100.0 * i_SpeedFactor;
ELSE
    o_SpeedPercent := 100.0 * MIN(c_MANUAL_SPEED_FACTOR, i_SpeedFactor);
END_IF
END_FUNCTION_BLOCK
