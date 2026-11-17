"""Web panel: view model, frame handling, HTTP/WebSocket API (no PLC, no Webots)."""

import copy
import time

import cv2
import numpy as np
import pytest
import zmq
from fastapi.testclient import TestClient

from bridge.protocol import FRAME, HMI_CMD, PLC_STATUS, decode, encode
from bridge.signal_map import hmi_write
from sim_config import load_config
from web.app import create_app
from web.frames import FrameBuffer, annotate
from web.panel_state import BAD, GOOD, STALE, active_alarms, build_view

STATUS = {
    "quality": GOOD,
    "plc": {"Status.StateText": "Running", "Status.State": 1, "Vision.OkCount": 7,
            "Safety.Zone": 1, "Safety.SpeedFactor": 0.3,
            "Alarms[6].Latched": True, "Alarms[6].Acked": True,
            "Alarms[1].Latched": True, "Alarms[1].Condition": True},
    "estop_pressed": False,
    "safety": {"warn_free": False, "prot_free": True, "lidar_ok": True, "points": [[0.5, 1.8]]},
    "vision": {"part": 3, "label": "scratch", "conf": 0.97, "boxes": [{}], "frame_seq": 11},
}


# ------------------------------------------------------------- view model
def test_good_status_is_shown():
    view = build_view(STATUS, age_s=0.1, camera_age_s=0.1, timeout_s=1.0)
    assert view["quality"] == GOOD and view["bridge_alive"] and view["camera_live"]
    assert view["plc"]["state"] == "Running" and view["plc"]["zone"] == "warning"
    assert view["lidar"]["points"] == [[0.5, 1.8]]
    assert view["inspection"]["label"] == "scratch"


def test_old_status_is_blanked_not_frozen():
    view = build_view(STATUS, age_s=3.0, camera_age_s=3.0, timeout_s=1.0)
    assert view["quality"] == BAD and not view["bridge_alive"] and not view["camera_live"]
    assert view["plc"] is None and view["lidar"] is None and view["inspection"] is None


def test_stale_plc_hides_plc_values_but_keeps_sim_data():
    view = build_view({**STATUS, "quality": STALE}, age_s=0.1, camera_age_s=None, timeout_s=1.0)
    assert view["quality"] == STALE and view["plc"] is None
    assert view["lidar"] is not None and not view["camera_live"]


def test_alarms_sorted_by_priority():
    alarms = active_alarms(STATUS["plc"])
    assert [a["code"] for a in alarms] == [1, 6]
    assert alarms[0]["cause_present"] and alarms[1]["acked"]


def test_hmi_write_mapping():
    assert hmi_write({"button": "Start"}) == {"Cell.Hmi.Start": True}
    assert hmi_write({"button": "jog"}) is None


# ----------------------------------------------------------------- frames
def jpeg(width=64, height=48):
    ok, data = cv2.imencode(".jpg", np.zeros((height, width, 3), np.uint8))
    return data.tobytes()


def test_frame_buffer_keeps_newest():
    buf = FrameBuffer(size=2)
    for seq in (1, 2, 3):
        buf.add(seq, bytes([seq]))
    assert buf.get(1) is None and buf.get(3) == b"\x03"
    assert buf.latest() == (3, b"\x03") and buf.age() < 1.0


def test_annotate_draws_coloured_boxes():
    boxes = [{"cls": 0, "conf": 0.98, "x0": 5, "y0": 15, "x1": 25, "y1": 40},
             {"cls": 1, "conf": 0.90, "x0": 35, "y0": 15, "x1": 60, "y1": 40}]
    image = cv2.imdecode(np.frombuffer(annotate(jpeg(), boxes, ("ok", "scratch")), np.uint8),
                         cv2.IMREAD_COLOR)
    green_edge, red_edge = image[30, 5], image[30, 35]       # left edge of each box
    assert green_edge[1] > 120 and green_edge[2] < 120
    assert red_edge[2] > 150 and red_edge[1] < 120


# -------------------------------------------------------------------- API
@pytest.fixture()
def panel():
    cfg = copy.deepcopy(load_config())
    cfg["link"] = {"sim_to_bridge": "tcp://127.0.0.1:15555",
                   "bridge_to_sim": "tcp://127.0.0.1:15556",
                   "camera_frames": "tcp://127.0.0.1:15557"}
    ctx = zmq.Context.instance()
    bridge_sub = ctx.socket(zmq.SUB)                 # plays the bridge
    bridge_sub.bind(cfg["link"]["sim_to_bridge"])
    bridge_sub.setsockopt_string(zmq.SUBSCRIBE, HMI_CMD)
    bridge_pub = ctx.socket(zmq.PUB)
    bridge_pub.bind(cfg["link"]["bridge_to_sim"])
    camera_pub = ctx.socket(zmq.PUB)                 # plays the camera controller
    camera_pub.bind(cfg["link"]["camera_frames"])
    with TestClient(create_app(cfg)) as client:
        # ZeroMQ slow joiner. A SUB socket sends its subscription to a newly
        # connected PUB only while the SUB is in use. The real bridge receives
        # all the time, so the test SUB is polled here to do the same.
        bridge_sub.poll(300)
        yield client, bridge_sub, bridge_pub, camera_pub
    for socket in (bridge_sub, bridge_pub, camera_pub):
        socket.close(linger=0)


def test_command_reaches_the_bridge(panel):
    client, bridge_sub, _, _ = panel
    assert client.post("/api/command", json={"button": "reset"}).status_code == 200
    assert bridge_sub.poll(2000)
    topic, payload, _ = decode(bridge_sub.recv_multipart())
    assert (topic, payload) == (HMI_CMD, {"button": "reset"})
    assert client.post("/api/command", json={"button": "jog"}).status_code == 400
    assert client.post("/api/command", json={"estop": True}).status_code == 200


def test_status_frames_and_inspection_image(panel):
    client, _, bridge_pub, camera_pub = panel
    assert client.get("/inspection.jpg").status_code == 404
    camera_pub.send_multipart(encode(FRAME, {"seq": 11}, jpeg()))
    time.sleep(0.2)
    status = {**STATUS, "vision": {**STATUS["vision"], "boxes": [
        {"cls": 1, "conf": 0.97, "x0": 5, "y0": 5, "x1": 30, "y1": 30}]}}
    for _ in range(5):
        bridge_pub.send_multipart(encode(PLC_STATUS, status))
        time.sleep(0.05)
    with client.websocket_connect("/ws") as ws:
        view = ws.receive_json()
    assert view["quality"] == GOOD and view["plc"]["ok_count"] == 7 and view["camera_live"]
    image = client.get("/inspection.jpg")
    assert image.status_code == 200 and image.headers["content-type"] == "image/jpeg"
    layout = client.get("/api/layout").json()
    assert layout["protective_field"] == [-0.6, 1.6, 0.5, 1.3]
    assert "Sorting Cell Panel" in client.get("/").text
