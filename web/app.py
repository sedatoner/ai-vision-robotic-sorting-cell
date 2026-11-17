"""Web panel: FastAPI + WebSocket, plain HTML/CSS/JS in web/static.

Data in (ZeroMQ, read in one background thread):
    bridge_to_sim  plc.status   PLC outputs, quality, latest sim data (bridge)
    camera_frames  frame        JPEG stream of the inspection camera

Data out:
    GET  /                 the panel (web/static/index.html)
    GET  /video.mjpg       live camera (MJPEG, a plain <img> in the browser)
    GET  /inspection.jpg   last inspected frame with the YOLO boxes
    GET  /api/layout       cell geometry for the LiDAR plan view
    POST /api/command      {"button": "start"|"stop"|"reset"} or {"estop": bool}
    WS   /ws               view model (web/panel_state.py) every push_period_s

Buttons go to the bridge as ``hmi.cmd`` (ZeroMQ), the bridge writes the PLC
pulse. The panel has no OPC UA connection and makes no decisions.

Usage (repository root):  python -m web.app   ->  http://127.0.0.1:8000
"""

from __future__ import annotations

import asyncio
import logging
import sys
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, AsyncIterator

import zmq

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT))

import uvicorn  # noqa: E402
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect  # noqa: E402
from fastapi.responses import FileResponse, Response, StreamingResponse  # noqa: E402
from fastapi.staticfiles import StaticFiles  # noqa: E402
from pydantic import BaseModel  # noqa: E402

from bridge.protocol import FRAME, HMI_CMD, PLC_STATUS, decode, encode  # noqa: E402
from bridge.signal_map import HMI_BUTTONS  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402
from web.frames import FrameBuffer, annotate  # noqa: E402
from web.panel_state import CLASS_NAMES, build_view  # noqa: E402

log = setup_logging("web")
STATIC = Path(__file__).resolve().parent / "static"


class Hub:
    """ZeroMQ side of the panel: newest status, camera frames, outgoing buttons."""

    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = cfg
        self.w_cfg = cfg["web"]
        self.ctx = zmq.Context.instance()
        self.frames = FrameBuffer(self.w_cfg["frame_buffer"])
        self.status: dict[str, Any] | None = None
        self.status_time: float | None = None
        self.inspection_jpeg: bytes | None = None
        self._inspection_key: tuple | None = None
        self._pub = self.ctx.socket(zmq.PUB)
        self._pub.setsockopt(zmq.LINGER, 0)
        self._pub.connect(cfg["link"]["sim_to_bridge"])
        self._pub_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._receive, name="zmq-receive", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
        self._pub.close()

    # ---------------------------------------------------------- receive
    def _receive(self) -> None:
        status_sub = self.ctx.socket(zmq.SUB)
        status_sub.connect(self.cfg["link"]["bridge_to_sim"])
        status_sub.setsockopt_string(zmq.SUBSCRIBE, PLC_STATUS)
        frame_sub = self.ctx.socket(zmq.SUB)
        frame_sub.setsockopt(zmq.RCVHWM, 4)
        frame_sub.connect(self.cfg["link"]["camera_frames"])
        frame_sub.setsockopt_string(zmq.SUBSCRIBE, FRAME)
        poller = zmq.Poller()
        poller.register(status_sub, zmq.POLLIN)
        poller.register(frame_sub, zmq.POLLIN)
        while not self._stop.is_set():
            for socket, _ in poller.poll(200):
                topic, payload, blob = decode(socket.recv_multipart())
                if topic == FRAME and blob:
                    self.frames.add(int(payload["seq"]), blob)
                elif topic == PLC_STATUS:
                    self._on_status(payload)
        status_sub.close()
        frame_sub.close()

    def _on_status(self, payload: dict[str, Any]) -> None:
        self.status, self.status_time = payload, time.monotonic()
        vision = payload.get("vision")
        if not vision or vision.get("frame_seq") is None:
            return
        key = (vision.get("part"), vision["frame_seq"])
        if key == self._inspection_key:
            return
        jpeg = self.frames.get(vision["frame_seq"])
        if jpeg is None:
            return                     # frame not (yet) here; try again with the next status
        self.inspection_jpeg = annotate(jpeg, vision.get("boxes", []), CLASS_NAMES)
        self._inspection_key = key

    # ------------------------------------------------------------- send
    def send_command(self, command: dict[str, Any]) -> None:
        with self._pub_lock:
            self._pub.send_multipart(encode(HMI_CMD, command))

    def view(self) -> dict[str, Any]:
        age = None if self.status_time is None else time.monotonic() - self.status_time
        return build_view(self.status, age, self.frames.age(), self.w_cfg["status_timeout_s"])


class Command(BaseModel):
    button: str | None = None
    estop: bool | None = None


def layout(cfg: dict[str, Any]) -> dict[str, Any]:
    """Plan-view geometry (world metres) for the LiDAR panel."""
    lay, lidar = cfg["layout"], cfg["lidar"]
    return {
        "belt": {"length": lay["belt_length"], "width": lay["belt_width"]},
        "camera_x": lay["camera_x"], "pick_x": lay["pick_x"],
        "reject_bin_xy": lay["reject_bin_xy"], "robot_xy": cfg["robot"]["base_xyz"][:2],
        "scanner_xy": lidar["pose_xy"],
        "warning_field": lidar["warning_field"], "protective_field": lidar["protective_field"],
    }


def create_app(cfg: dict[str, Any]) -> FastAPI:
    hub = Hub(cfg)
    w_cfg = cfg["web"]

    @asynccontextmanager
    async def lifespan(_: FastAPI) -> AsyncIterator[None]:
        hub.start()
        log.info("Web panel on http://%s:%d", w_cfg["host"], w_cfg["port"])
        yield
        hub.stop()

    app = FastAPI(title="Sorting Cell Panel", lifespan=lifespan)
    app.state.hub = hub
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/")
    def index() -> FileResponse:
        return FileResponse(STATIC / "index.html")

    @app.get("/api/layout")
    def get_layout() -> dict[str, Any]:
        return layout(cfg)

    @app.post("/api/command")
    def command(cmd: Command) -> dict[str, Any]:
        if cmd.estop is not None:
            message: dict[str, Any] = {"estop": cmd.estop}
        elif cmd.button and cmd.button.lower() in HMI_BUTTONS:
            message = {"button": cmd.button.lower()}
        else:
            raise HTTPException(400, "expected a known button or estop")
        hub.send_command(message)
        log.info("Panel command: %s", message)
        return {"sent": message, "bridge_alive": hub.view()["bridge_alive"]}

    @app.get("/inspection.jpg")
    def inspection() -> Response:
        if hub.inspection_jpeg is None:
            raise HTTPException(404, "no inspection yet")
        return Response(hub.inspection_jpeg, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store"})

    @app.get("/video.mjpg")
    async def video() -> StreamingResponse:
        async def stream() -> AsyncIterator[bytes]:
            last_seq = None
            while True:
                seq, jpeg = hub.frames.latest()
                if jpeg is not None and seq != last_seq:
                    last_seq = seq
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                           + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                await asyncio.sleep(1.0 / w_cfg["video_fps"])
        return StreamingResponse(stream(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.websocket("/ws")
    async def websocket(ws: WebSocket) -> None:
        await ws.accept()
        try:
            while True:
                await ws.send_json(hub.view())
                await asyncio.sleep(w_cfg["push_period_s"])
        except (WebSocketDisconnect, RuntimeError):
            pass

    return app


def main() -> None:
    cfg = load_config()
    uvicorn.run(create_app(cfg), host=cfg["web"]["host"], port=cfg["web"]["port"],
                log_level="warning")


if __name__ == "__main__":
    main()
