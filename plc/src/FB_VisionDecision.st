(* =====================================================================
   FB_VisionDecision - OK/NOK decision from the vision result
   ---------------------------------------------------------------------
   Fail-safe rule: a part is OK only if the model says "ok" with a
   confidence of at least i_OkMinConf. Every defect class, an unsure "ok"
   and "no detection" (class -1) give NOK.
   ===================================================================== *)
FUNCTION_BLOCK FB_VisionDecision
VAR_INPUT
    i_Class         : INT;          (* -1 none, 0 ok, 1..3 defects *)
    i_Confidence    : REAL;         (* 0..1 *)
    i_OkMinConf     : REAL;         (* e.g. c_OK_MIN_CONF *)
END_VAR
VAR_OUTPUT
    o_IsNok         : BOOL;
    o_Decision      : INT;          (* c_DECISION_OK / c_DECISION_NOK *)
END_VAR

o_IsNok := NOT ((i_Class = c_CLASS_OK) AND (i_Confidence >= i_OkMinConf));
IF o_IsNok THEN
    o_Decision := c_DECISION_NOK;
ELSE
    o_Decision := c_DECISION_OK;
END_IF
END_FUNCTION_BLOCK
