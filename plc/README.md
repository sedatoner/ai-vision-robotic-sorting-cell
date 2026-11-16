# PLC (CODESYS, IEC 61131-3 Structured Text)

## Files

| Path | What it is |
|---|---|
| `src/*.st` | **Source of truth.** One file per POU, DUT or GVL, in plain IEC text |
| `tools/import_to_codesys.py` | CODESYS script that creates or updates all objects in the open project, builds it and exports PLCopenXML |
| `tools/plc_scenario_test.py` | Automated scenario test over OPC UA (see `docs/test_scenarios.md`) |
| `export/SortingCell.xml` | PLCopenXML export, written by the import script |
| `codesys/` | The CODESYS project file (`SortingCell.project`) |

## Program structure

| POU | Purpose |
|---|---|
| `PRG_Main` | MainTask (10 ms). Calls the FBs in a fixed order and maps them to the `Cell` process image |
| `FB_CellStateMachine` | States Idle, Running, Paused, Fault, Manual and EStop. A new Start is always needed after a stop |
| `FB_Conveyor` | Belt run command and speed (auto / jog / safety factor) |
| `FB_RobotInterface` | Pick handshake PickCmd / Busy / Done, with timeout |
| `FB_VisionDecision` | OK only if the `ok` confidence is ≥ 0.90 (fail-safe) |
| `FB_PartTracking` | FIFO of decisions between the camera and the robot |
| `FB_LidarSafety` | Warning field gives 30 % speed. Protective field gives a latched stop |
| `FB_AlarmManager` | Latched, acknowledgeable, prioritised alarms |
| `FB_CommWatchdog` | Heartbeat supervision (bridge, vision service) |

* **Data types and lists:** `DUT ST_*` (signal groups), `GVL Cell` (OPC UA tags,
  see `docs/tag_list.md`) and `GVL_Const` (constants).
* **Naming:** prefixes `i_` input, `o_` output, `s_` static, `c_` constant and
  `v_` temporary. Struct members in `Cell` have no prefix, because they are the
  public tag names.

## Portability to Siemens TIA Portal (S7-1500)

The code was written so that it can move to TIA Portal / PLCSIM Advanced
with few changes:

* **Standard elements only:** standard IEC 61131-3 ST with `TON`, `R_TRIG`
  and `F_TRIG`. There are no CODESYS libraries and no OOP features (methods,
  interfaces, properties).
* **No ENUM types:** states, zones and decisions are INT constants, because
  TIA Portal has no ENUM type.
* **To adapt in TIA:**
  * The `{attribute 'symbol' := 'readwrite'}` pragma in `Cell.st` is
    CODESYS-specific. In TIA, make the tags of the `Cell` DB "Accessible from
    HMI/OPC UA".
  * Global constants become a constant table or DB.
  * Struct types (`TYPE … STRUCT`) become PLC data types (UDT).
  * TIA needs a DB for each FB instance. The multi-instances in `PRG_Main`
    map to an OB1 with a static DB, or to `PRG_Main` as an FB.
  * Strings: `STRING(20)` is the same in both.
* **OPC UA server:** S7-1500 has a built-in server (needs a runtime licence).
  The node ids change, which is why the bridge reads the node prefix from
  `config.yaml`.

## Setup (CODESYS 3.5 SP22, Windows)

1. Start the runtime: tray icon *CODESYS Control Win V3 x64* → **Start PLC**.
   Without a licence the runtime stops after about 2 hours; restart it there.
2. CODESYS: **File → New Project → Standard project**, name `SortingCell`, location `plc/codesys`,
   device *CODESYS Control Win V3 x64*.
3. **Tools → Scripting → Execute Script File** → `plc/tools/import_to_codesys.py`.
4. Check for a *Symbol Configuration* object. If the script could not create one, add it by hand:
   right-click *Application* → **Add Object → Symbol Configuration** → tick
   *Support OPC UA features*. The GVL `Cell` is exported by its attribute; to see it, use
   **View → Symbols exported via Attribute**.
5. Device → *Communication Settings* → **Scan Network** → select the PC. Create a device user
   on first login.
6. **Online → Login** → download → **Debug → Start**.
7. Create the OPC UA server certificate: **View → Security Screen → Devices → Use Cases →
   OPC UA Server** → *Create a new certificate*. Then restart the PLC (tray icon).
8. Set the device user in `config.yaml` (`opcua.username`) and the password in the
   environment: `$env:CELL_OPCUA_PASSWORD = "..."`.
9. Run `python plc/tools/plc_scenario_test.py` once. It fails with `BadSecurityChecksFailed`,
   and CODESYS puts the client certificate into quarantine. In the Security Screen, move
   *SortingCellBridge* from **Quarantined** to **Trusted**.
10. Run `python plc/tools/plc_scenario_test.py` again. Expected result: `ALL SCENARIOS PASSED`.
