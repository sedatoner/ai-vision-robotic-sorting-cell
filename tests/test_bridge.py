"""Tests for the bridge building blocks (no PLC, no Webots needed)."""

import time

import zmq

from bridge.protocol import CMD_CONVEYOR, CONVEYOR_STATE, decode, encode
from bridge.quality import BAD, GOOD, STALE, DataQuality
from bridge.signal_map import changed, plc_inputs, rising, sim_commands
from inspection import NO_PART, Box, select_part
from sim_link import SimLink
from sorting_stats import SortingStats, destination


def test_protocol_roundtrip_with_blob():
    topic, payload, blob = decode(encode("frame", {"seq": 3}, b"\xff\xd8"))
    assert (topic, payload, blob) == ("frame", {"seq": 3}, b"\xff\xd8")
    assert decode(encode("x", {}))[2] is None


def test_plc_inputs_safe_defaults_without_messages():
    values = plc_inputs(None, None, None, {"lidar": False}, estop_ok=False)
    assert not any(values.values())          # every input FALSE = not safe / no part


def test_plc_inputs_lidar_stub_and_sensors():
    values = plc_inputs({"pe_camera": True, "pe_pick": False}, {"busy": True}, None,
                        {"lidar": True}, estop_ok=True)
    assert values["Cell.Conveyor.PhotoEyeCamera"] and not values["Cell.Conveyor.PhotoEyePick"]
    assert values["Cell.Robot.Busy"] and not values["Cell.Robot.Done"]
    assert values["Cell.Safety.ProtFieldFree"] and values["Cell.Safety.LidarOk"]
    assert values["Cell.Safety.EStopOk"]


def test_changed_only_returns_differences():
    assert changed({"a": 1, "b": True}, {"a": 1, "b": False}) == {"b": True}
    assert changed({"a": 1}, {}) == {"a": 1}


def test_sim_commands_fail_safe_when_quality_not_good():
    out = {"Cell.Conveyor.Run": True, "Cell.Conveyor.SpeedPercent": 100.0,
           "Cell.Robot.PickCmd": True, "Cell.Robot.SpeedFactor": 1.0}
    assert sim_commands(out, GOOD) == ({"run": True, "speed_percent": 100.0},
                                       {"pick": True, "speed_factor": 1.0})
    for quality in (STALE, BAD):
        conveyor, robot = sim_commands(out, quality)
        assert not conveyor["run"] and not robot["pick"]


def test_rising_edge():
    assert rising(False, True) and not rising(True, True) and not rising(True, False)


def test_data_quality_states():
    now = [0.0]
    q = DataQuality(stale_after=1.0, clock=lambda: now[0])
    assert q.value == BAD
    q.set_connected(True)
    assert q.value == STALE                  # no heartbeat yet
    q.heartbeat(5)
    assert q.value == GOOD
    now[0] = 0.9
    q.heartbeat(5)                           # same value: no progress
    now[0] = 1.5
    assert q.value == STALE
    q.heartbeat(6)
    assert q.value == GOOD
    q.set_connected(False)
    assert q.value == BAD


def test_select_part_nearest_to_centre():
    edge = Box(0, 0.99, 0, 0, 100, 100)
    centre = Box(2, 0.8, 270, 200, 370, 300)
    assert select_part([edge, centre], 640, 480) is centre
    assert select_part([], 640, 480) is None
    assert NO_PART == -1


def test_sorting_stats_and_destination():
    reject = (0.95, -0.6)
    assert destination(0.9, -0.55, reject, 1.5) == "reject"
    assert destination(1.7, 0.0, reject, 1.5) == "ok"
    assert destination(0.0, 0.8, reject, 1.5) == "floor"
    stats = SortingStats()
    assert stats.add(True, "ok") == "ok_passed"
    assert stats.add(False, "reject") == "nok_rejected"
    assert stats.add(False, "ok") == "nok_passed"
    assert stats.add(True, "floor") == "lost"
    assert stats.accuracy == 2 / 3


def test_sim_link_receives_commands_and_times_out():
    ctx = zmq.Context.instance()
    bridge_sub, bridge_pub = ctx.socket(zmq.SUB), ctx.socket(zmq.PUB)
    sub_port = bridge_sub.bind_to_random_port("tcp://127.0.0.1")
    pub_port = bridge_pub.bind_to_random_port("tcp://127.0.0.1")
    bridge_sub.setsockopt_string(zmq.SUBSCRIBE, "")
    cfg = {"sim_to_bridge": f"tcp://127.0.0.1:{sub_port}",
           "bridge_to_sim": f"tcp://127.0.0.1:{pub_port}", "command_timeout_s": 0.3}
    link = SimLink(cfg, subscribe=(CMD_CONVEYOR,))
    try:
        deadline = time.monotonic() + 3
        while link.fresh(CMD_CONVEYOR) is None and time.monotonic() < deadline:
            bridge_pub.send_multipart(encode(CMD_CONVEYOR, {"run": True, "speed_percent": 30.0}))
            time.sleep(0.05)
            link.poll()
        assert link.fresh(CMD_CONVEYOR) == {"run": True, "speed_percent": 30.0}
        time.sleep(0.4)
        assert link.fresh(CMD_CONVEYOR) is None          # command too old -> stop

        received = None
        deadline = time.monotonic() + 3
        while received is None and time.monotonic() < deadline:
            link.publish(CONVEYOR_STATE, {"pe_camera": True})
            if bridge_sub.poll(50):
                received = decode(bridge_sub.recv_multipart())
        assert received == (CONVEYOR_STATE, {"pe_camera": True}, None)
    finally:
        link.close()
        bridge_sub.close()
        bridge_pub.close()
