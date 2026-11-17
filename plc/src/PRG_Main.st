(* =====================================================================
   PRG_Main - cyclic main program of the sorting cell (MainTask)
   ---------------------------------------------------------------------
   Reads the process image (GVL Cell, written by the OPC UA bridge),
   calls the function blocks in a fixed order and writes the outputs
   back to Cell. All control and safety decisions are made here; the
   Python side only delivers sensor data and displays the results.
   Order: HMI -> watchdogs -> vision/tracking -> safety -> robot
          -> alarms -> state machine -> conveyor -> outputs
   ===================================================================== *)
PROGRAM PRG_Main
VAR
    s_BridgeWatchdog : FB_CommWatchdog;
    s_VisionWatchdog : FB_CommWatchdog;
    s_Decision       : FB_VisionDecision;
    s_Tracking       : FB_PartTracking;
    s_Safety         : FB_LidarSafety;
    s_Robot          : FB_RobotInterface;
    s_Alarms         : FB_AlarmManager;
    s_StateMachine   : FB_CellStateMachine;
    s_Conveyor       : FB_Conveyor;

    s_ManualPickReq  : BOOL;        (* manual pick requested, until done *)
    s_AlarmCond      : ARRAY[1..6] OF BOOL;
END_VAR
VAR_TEMP
    v_Start         : BOOL;
    v_Stop          : BOOL;
    v_Reset         : BOOL;
    v_ManualPick    : BOOL;
    v_State         : INT;
    v_RobotEnable   : BOOL;
    v_RobotRequest  : BOOL;
END_VAR

(* ---- 1. HMI pulse commands: read once, then clear ---------------- *)
v_Start := Cell.Hmi.Start;
v_Stop := Cell.Hmi.Stop;
v_Reset := Cell.Hmi.Reset;
v_ManualPick := Cell.Hmi.ManualPick;
Cell.Hmi.Start := FALSE;
Cell.Hmi.Stop := FALSE;
Cell.Hmi.Reset := FALSE;
Cell.Hmi.ManualPick := FALSE;

v_State := s_StateMachine.o_State;  (* state of the previous cycle *)

(* ---- 2. Communication watchdogs ---------------------------------- *)
s_BridgeWatchdog(i_Counter := Cell.Comm.BridgeHeartbeat, i_Timeout := c_BRIDGE_TIMEOUT);
s_VisionWatchdog(i_Counter := Cell.Vision.Heartbeat, i_Timeout := c_VISION_TIMEOUT);

(* ---- 3. Vision decision and part tracking ------------------------ *)
s_Decision(i_Class := Cell.Vision.ResultClass,
           i_Confidence := Cell.Vision.ResultConfidence,
           i_OkMinConf := c_OK_MIN_CONF);

s_Tracking(i_PeCamera := Cell.Conveyor.PhotoEyeCamera,
           i_PePick := Cell.Conveyor.PhotoEyePick,
           i_ResultId := Cell.Vision.ResultId,
           i_ResultIsNok := s_Decision.o_IsNok,
           i_PickDone := s_Robot.o_PickDone,    (* pulse from the previous cycle *)
           i_PickActive := s_Robot.o_Active);   (* previous cycle *)

(* ---- 4. LiDAR safety --------------------------------------------- *)
s_Safety(i_WarnFieldFree := Cell.Safety.WarnFieldFree,
         i_ProtFieldFree := Cell.Safety.ProtFieldFree,
         i_LidarOk := Cell.Safety.LidarOk,
         i_InputsValid := s_BridgeWatchdog.o_Ok,
         i_Reset := v_Reset);

(* ---- 5. Robot ---------------------------------------------------- *)
IF v_ManualPick AND v_State = c_STATE_MANUAL THEN
    s_ManualPickReq := TRUE;
END_IF
IF v_State <> c_STATE_MANUAL OR s_Robot.o_PickDone THEN
    s_ManualPickReq := FALSE;
END_IF

v_RobotEnable := (v_State = c_STATE_RUNNING) OR (v_State = c_STATE_MANUAL)
                 OR (v_State = c_STATE_PAUSED AND s_Robot.o_Active);   (* finish current pick *)
IF v_State = c_STATE_MANUAL THEN
    v_RobotRequest := s_ManualPickReq;
ELSE
    v_RobotRequest := s_Tracking.o_NokAtPick;
END_IF

s_Robot(i_Enable := v_RobotEnable AND s_Safety.o_SpeedFactor > 0.0,
        i_Request := v_RobotRequest,
        i_Busy := Cell.Robot.Busy,
        i_Done := Cell.Robot.Done,
        i_Error := Cell.Robot.Error,
        i_Timeout := SEL(s_Safety.o_SpeedFactor < 1.0, c_PICK_TIMEOUT, c_PICK_TIMEOUT_SLOW));

(* ---- 6. Alarms --------------------------------------------------- *)
s_AlarmCond[c_ALM_ESTOP] := NOT Cell.Safety.EStopOk;
s_AlarmCond[c_ALM_LIDAR_FAULT] := s_Safety.o_LidarFault;
s_AlarmCond[c_ALM_BRIDGE_COMM] := NOT s_BridgeWatchdog.o_Ok;
s_AlarmCond[c_ALM_CAMERA_COMM] := NOT s_VisionWatchdog.o_Ok;
s_AlarmCond[c_ALM_ROBOT] := s_Robot.o_Fault OR (Cell.Robot.Error AND s_BridgeWatchdog.o_Ok);
s_AlarmCond[c_ALM_PROTECTIVE_STOP] := s_Safety.o_DangerPresent;

s_Alarms(i_Conditions := s_AlarmCond, i_Reset := v_Reset, io_Alarms := Cell.Alarms);

(* ---- 7. State machine -------------------------------------------- *)
s_StateMachine(i_Start := v_Start,
               i_Stop := v_Stop,
               i_Reset := v_Reset,
               i_ManualMode := Cell.Hmi.ManualMode,
               i_EStopOk := Cell.Safety.EStopOk,
               i_AlarmLatched := s_Alarms.o_AnyLatched,
               i_StartPermissive := s_BridgeWatchdog.o_Ok AND s_VisionWatchdog.o_Ok
                                    AND NOT s_Safety.o_ProtectiveStop);
v_State := s_StateMachine.o_State;

(* ---- 8. Conveyor ------------------------------------------------- *)
s_Conveyor(i_AutoRun := (v_State = c_STATE_RUNNING),
           i_HoldForPick := s_Tracking.o_NokAtPick OR s_Robot.o_Active,
           i_Jog := Cell.Hmi.JogConveyor AND (v_State = c_STATE_MANUAL),
           i_SpeedFactor := s_Safety.o_SpeedFactor);

(* ---- 9. Outputs to the process image ----------------------------- *)
Cell.Conveyor.Run := s_Conveyor.o_Run;
Cell.Conveyor.SpeedPercent := s_Conveyor.o_SpeedPercent;

Cell.Robot.PickCmd := s_Robot.o_PickCmd;
(* The robot may only move while the state allows it: after a protective
   stop + Reset the arm must not resume its interrupted motion before Start. *)
Cell.Robot.SpeedFactor := SEL(v_RobotEnable, 0.0, s_Safety.o_SpeedFactor);
IF s_Robot.o_PickDone THEN
    Cell.Robot.PickCount := Cell.Robot.PickCount + 1;
END_IF

Cell.Vision.ServiceOk := s_VisionWatchdog.o_Ok;
IF Cell.Vision.ResultId = 0 THEN
    Cell.Vision.LastDecision := c_DECISION_NONE;
ELSE
    Cell.Vision.LastDecision := s_Decision.o_Decision;
END_IF
Cell.Vision.OkCount := s_Tracking.o_OkCount;
Cell.Vision.NokCount := s_Tracking.o_NokCount;
Cell.Vision.QueueCount := s_Tracking.o_QueueCount;
Cell.Vision.MissingResults := s_Tracking.o_MissingResults;
Cell.Vision.IgnoredPickEdges := s_Tracking.o_IgnoredPickEdges;

Cell.Safety.Zone := s_Safety.o_Zone;
Cell.Safety.SpeedFactor := s_Safety.o_SpeedFactor;
Cell.Safety.ProtectiveStop := s_Safety.o_ProtectiveStop;

Cell.Comm.BridgeOk := s_BridgeWatchdog.o_Ok;

Cell.Status.State := v_State;
Cell.Status.StateText := s_StateMachine.o_StateText;
Cell.Status.ReadyToStart := s_StateMachine.o_ReadyToStart;
Cell.Status.PlcHeartbeat := Cell.Status.PlcHeartbeat + 1;
Cell.Status.ActiveAlarms := s_Alarms.o_LatchedCount;
Cell.Status.UnackedAlarms := s_Alarms.o_UnackedCount;
Cell.Status.HighestPriority := s_Alarms.o_HighestPriority;
END_PROGRAM
