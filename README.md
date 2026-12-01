# AI Vision-Guided Robotic Sorting Cell with LiDAR Safety

A production cell that runs entirely in simulation. Parts on a conveyor are
inspected by a **YOLO** model. A **CODESYS PLC** decides OK/NOK and commands a
**UR5e** robot, which uses its own wrist camera to pick the defective parts. A
**2D safety LiDAR** slows the line down or stops it when a person comes near.
A **web panel** shows the whole cell live.

There is no physical hardware: Webots simulates the cell, and CODESYS Control Win runs
the real IEC 61131-3 PLC program over OPC UA.

![Web panel](docs/images/panel_nok.png)

## Demo

![Demo: the running cell in Webots](docs/media/demo.gif)

The cell running in Webots: parts on the belt, the UR5e sorting a defective
part into the reject bin, and the controller log. Full-quality video:
[docs/media/demo.mp4](docs/media/demo.mp4).

## Highlights

* **All control and safety decisions are made in the PLC.** Python only senses,
  moves data and visualises.
* **Synthetic training data:** 2 000 auto-labelled images from Webots with
  domain randomisation. YOLO11n reaches **mAP50 0.995** on the test split.
  A fail-safe rule in the PLC accepts a part as OK only if the confidence is ≥ 0.90.
* **Vision-guided robot:** the eye-in-hand pick camera locates each part.
  Geometric inverse kinematics (UR5e, tool pointing down) and movej/movel
  trajectories are written from scratch and unit tested.
* **LiDAR safety:** warning field → 30 % speed, protective field → protective
  stop, latched. After the person leaves, the cell restarts only with
  **Reset + Start**, and the robot also stays frozen until Start.
* **No stale data:** every layer has a heartbeat or timeout. The panel shows
  data quality (Good / Stale / Bad) and blanks values instead of freezing them.
* **Measured end-to-end:** the simulator knows each part's real defect, so
  sorting accuracy is checked against ground truth. In the recorded runs it
  was **100 %**.

## Architecture

```mermaid
flowchart LR
    subgraph Webots["Webots R2025a (simulation)"]
        CONV[conveyor<br/>belt + photo eyes]
        CAM[inspection camera]
        UR[UR5e controller<br/>pick program, IK,<br/>wrist camera]
        LID[safety scanner<br/>2D LiDAR fields]
        SUP[cell supervisor<br/>parts + ground truth]
    end
    VIS[vision service<br/>YOLO11n, CPU]
    BR[bridge<br/>ZeroMQ ⇄ OPC UA]
    PLC[CODESYS PLC<br/>IEC 61131-3 ST<br/>all decisions]
    WEB[web panel<br/>FastAPI + WebSocket]

    CONV -- photo eyes --> BR
    UR -- Busy / Done / Error --> BR
    LID -- fields free / scanner ok --> BR
    SUP -- sorting stats --> BR
    CAM -- frames --> VIS
    CAM -- frames --> WEB
    BR -- inspect --> VIS
    VIS -- class + confidence --> BR
    BR <-- OPC UA, Basic256Sha256 --> PLC
    BR -- belt / robot commands --> CONV
    BR -- PickCmd, speed factor --> UR
    BR -- status --> WEB
    WEB -- buttons --> BR
```

Details: [docs/architecture.md](docs/architecture.md).

| Layer | Technology |
|---|---|
| 3D simulation | Webots R2025a, world written as text, Python controllers |
| PLC | CODESYS Control Win V3, Structured Text, OPC UA server |
| AI | Ultralytics YOLO11n, OpenCV |
| Communication | OPC UA (`asyncua`), ZeroMQ between the Python processes |
| Web panel | FastAPI, WebSocket, plain HTML/CSS/JS |

## Screenshots

| | |
|---|---|
| ![Webots cell](docs/images/webots_cell.png) | ![CODESYS project](docs/images/codesys_project.png) |
| Webots: conveyor, UR5e with vacuum tool and wrist camera, bins, LiDAR, operator | CODESYS: one FB per function, `Cell` GVL as the OPC UA interface |
| ![OK part](docs/images/panel_ok.png) | ![LiDAR view](docs/images/panel_lidar.png) |
| Panel: live camera and the last inspected frame (OK part) | Panel: counters, line status, alarms, LiDAR plan view |

## Model metrics

YOLO11n, 4 classes (`ok`, `scratch`, `color`, `missing_pin`), held-out test split:

| Class | Precision | Recall | mAP50 | mAP50-95 |
|---|---:|---:|---:|---:|
| ok | 0.996 | 1.000 | 0.995 | 0.995 |
| scratch | 0.999 | 1.000 | 0.995 | 0.995 |
| color | 1.000 | 0.926 | 0.995 | 0.992 |
| missing_pin | 0.999 | 1.000 | 0.995 | 0.995 |
| **all** | **0.998** | **0.982** | **0.995** | **0.994** |

At the deployment threshold the only errors were three grey colour-defect parts
predicted as OK, at 0.53–0.71 confidence. The PLC's OK ≥ 0.90 rule rejects
them, so the cell fails safe. Inference takes about 120–190 ms on the CPU.
Full report: [docs/model_report.md](docs/model_report.md).

## Repository layout

```
webots/     worlds/, protos/, controllers/, lib/ (pure, unit-tested helpers)
plc/        src/ (ST, one POU per file), export/ (PLCopenXML), tools/ (import, tests)
ai/         dataset packaging, Colab training notebook, inference, evaluation
bridge/     OPC UA client, signal mapping, data quality
web/        FastAPI app, view model, static/ (HTML/CSS/JS)
docs/       architecture, tag list, state diagram, alarms, tests, model report
tests/      pytest unit tests (no Webots / PLC needed)
config.yaml every address, tag prefix, threshold and geometry
```

## Installation (Windows)

1. **Python 3.11+**, then from the repository root:
   ```
   python -m pip install -r requirements.txt
   ```
2. **Webots R2025a.** Under **Tools → Preferences → Python command**, set the
   Python interpreter that has the requirements installed.
3. **CODESYS 3.5 SP22** + **CODESYS Control Win V3 x64.** Create the project,
   import the ST sources with the script, and set up the OPC UA user and
   certificate as described step by step in [plc/README.md](plc/README.md).
4. The YOLO model is in the repository (`ai/models/best.pt`). To rebuild it, see
   [docs/model_report.md](docs/model_report.md) (dataset generation in Webots,
   training in `ai/train_colab.ipynb`).

## Running the cell

1. Tray icon **CODESYS Control Win V3 x64 → Start PLC**. In CODESYS:
   **Online → Login**, **Debug → Start**.
2. PowerShell in the repository root:
   ```
   $env:CELL_OPCUA_PASSWORD = "..."
   python run_cell.py
   ```
   This starts the vision service, the bridge and the web panel.
3. Webots: open `webots/worlds/sorting_cell.wbt` (**File → Reload World** after changes).
4. Browser: **http://127.0.0.1:8000** → **Reset** → **Start**.
5. Operator: click into the Webots 3D view, then press **1** (outside), **2**
   (warning field) or **3** (protective field).

## Demo scenarios

| Scenario | What to do | What happens |
|---|---|---|
| Normal operation | Reset, Start | Parts are inspected at the camera. OK parts run into the green bin |
| NOK sorting | Wait for a defective part | The belt stops at the pick photo eye. The robot locates the part with its wrist camera and places it in the red bin, then the belt restarts |
| Person approaches | Key **2** | Belt and robot slow to 30 %. Key **1** → back to 100 % automatically |
| Person in the danger zone | Key **3**, then **1** | Protective stop, alarm #6. Nothing restarts by itself. Reset alone keeps everything stopped; only **Start** runs the cell again |
| E-Stop | **E-STOP** on the panel | State EStop, alarm #1; release, Reset, Start |
| Communication loss | Stop `run_cell.py` (or pause Webots) | Belt and robot stop within 0.5 s, PLC Fault (alarm #3/#4). The panel blanks its values / shows NO SIGNAL |

## Tests

| Level | How | Result |
|---|---|---|
| Unit tests | `python -m pytest` (kinematics, IK, trajectories, pick program, part locator, LiDAR fields, bridge, web) | 89 passed |
| PLC scenarios | `python plc/tools/plc_scenario_test.py` drives the real PLC over OPC UA | 12/12 passed |
| Integrated | Webots + PLC + `run_cell.py`: bridge, robot, LiDAR and panel scenarios | all passed, 100 % sorting accuracy |

All scenarios and results: [docs/test_scenarios.md](docs/test_scenarios.md).

## Documentation

* [Architecture and design decisions](docs/architecture.md)
* [OPC UA tag list](docs/tag_list.md)
* [State machine](docs/state_diagram.md)
* [Alarm list](docs/alarm_list.md)
* [Test scenarios and results](docs/test_scenarios.md)
* [Vision model report](docs/model_report.md)
* [PLC setup and TIA Portal notes](plc/README.md)

## Portability to Siemens TIA Portal

The ST code uses only standard IEC 61131-3 elements (`TON`, `R_TRIG`,
`F_TRIG`, structs, INT constants instead of ENUMs), and it uses no CODESYS
libraries. It is meant to move to an S7-1500 with PLCSIM Advanced. The
CODESYS-specific parts are the symbol pragma and the OPC UA node prefix (in
`config.yaml`). The list of changes is in
[plc/README.md](plc/README.md#portability-to-siemens-tia-portal-s7-1500).

## Limitations

* The safety functions (LiDAR fields, protective stop, E-Stop) are modelled in
  a standard PLC and in Python, to show the logic. A real cell needs a safety
  PLC or the scanner's OSSD outputs (PL d) and a hard-wired E-Stop.
* The web panel binds to localhost and has no user login.
* The CODESYS runtime without a licence stops after about 2 hours (tray → Start PLC).
