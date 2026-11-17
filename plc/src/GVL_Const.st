(* =====================================================================
   GVL_Const - constants of the sorting cell
   ---------------------------------------------------------------------
   States, zones and decisions are INT constants instead of ENUMs:
   OPC UA clients see plain numbers and the code ports to Siemens TIA
   Portal (no ENUM type there) without changes.
   ===================================================================== *)
VAR_GLOBAL CONSTANT
    (* Cell states (Cell.Status.State) *)
    c_STATE_IDLE            : INT := 0;
    c_STATE_RUNNING         : INT := 1;
    c_STATE_PAUSED          : INT := 2;
    c_STATE_FAULT           : INT := 3;
    c_STATE_MANUAL          : INT := 4;
    c_STATE_ESTOP           : INT := 5;

    (* LiDAR zone (Cell.Safety.Zone) *)
    c_ZONE_CLEAR            : INT := 0;
    c_ZONE_WARNING          : INT := 1;
    c_ZONE_DANGER           : INT := 2;
    c_ZONE_FAULT            : INT := 3;

    (* Vision classes (Cell.Vision.ResultClass) - same ids as the YOLO model *)
    c_CLASS_NONE            : INT := -1;     (* no part detected *)
    c_CLASS_OK              : INT := 0;      (* 1 scratch, 2 color, 3 missing_pin = NOK *)

    (* Sorting decision (Cell.Vision.LastDecision) *)
    c_DECISION_NONE         : INT := 0;
    c_DECISION_OK           : INT := 1;
    c_DECISION_NOK          : INT := 2;

    (* Fail-safe vision rule: OK only if the "ok" confidence is at least this
       value (see docs/model_report.md, section 5) *)
    c_OK_MIN_CONF           : REAL := 0.90;

    (* Speeds as a factor of the nominal speed *)
    c_WARN_SPEED_FACTOR     : REAL := 0.3;   (* person in the LiDAR warning field *)
    c_MANUAL_SPEED_FACTOR   : REAL := 0.3;   (* conveyor jog in Manual *)

    (* Timeouts *)
    c_BRIDGE_TIMEOUT        : TIME := T#1S;  (* OPC UA bridge heartbeat *)
    c_VISION_TIMEOUT        : TIME := T#2S;  (* vision service heartbeat *)
    c_PICK_TIMEOUT          : TIME := T#15S; (* complete pick cycle, ~4 s at full speed *)
    c_PICK_TIMEOUT_SLOW     : TIME := T#40S; (* same at reduced speed (warning field, ~13 s) *)

    (* Part tracking queue between camera and robot *)
    c_QUEUE_SIZE            : INT := 16;

    (* Alarms: index in Cell.Alarms[], see docs/alarm_list.md *)
    c_ALARM_COUNT           : INT := 6;
    c_ALM_ESTOP             : INT := 1;
    c_ALM_LIDAR_FAULT       : INT := 2;
    c_ALM_BRIDGE_COMM       : INT := 3;
    c_ALM_CAMERA_COMM       : INT := 4;
    c_ALM_ROBOT             : INT := 5;
    c_ALM_PROTECTIVE_STOP   : INT := 6;
    (* 1 = highest priority *)
    c_ALARM_PRIORITY        : ARRAY[1..6] OF INT := [1, 1, 2, 2, 2, 3];
END_VAR
