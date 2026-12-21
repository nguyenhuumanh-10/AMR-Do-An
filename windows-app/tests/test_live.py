import base64
import json
from threading import Condition
from time import monotonic, sleep
import unittest
import zlib

from amr_control_center.live import (
    GATEWAY_TTL, LEGACY_PING_INTERVAL, MAX_LINE, PING_TIMEOUT, RECONNECT_INTERVAL,
    SNAPSHOT_TTL, LiveBackend, _Lines,
)


TS = "2026-11-19T08:00:00+00:00"


def packet(kind, seq, data, *, session="a", version=1):
    frame = {"v": version, "type": kind, "session_id": session, "seq": seq, "ts": TS, "data": data}
    return json.dumps(frame, ensure_ascii=False).encode("utf-8") + b"\n"


class SerialFixture:
    def __init__(self):
        self.writes = []
        self.closed = False
        self._lock = Condition()
        self._received = bytearray()

    @property
    def in_waiting(self):
        with self._lock:
            return len(self._received)

    def put(self, data):
        with self._lock:
            self._received.extend(data)
            self._lock.notify_all()

    def read(self, size):
        with self._lock:
            self._lock.wait_for(lambda: self._received or self.closed, timeout=0.012)
            chunk = bytes(self._received[:size])
            del self._received[:size]
            return chunk

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        with self._lock:
            self.closed = True
            self._lock.notify_all()


class LiveBackendTests(unittest.TestCase):
    def setUp(self):
        self.now = 20.0
        self.serials = []
        self.open_options = []
        self.backend = LiveBackend(serial_factory=self.open_serial, clock=lambda: self.now)

    def tearDown(self):
        self.backend.close()
        self.wait(lambda: all(serial.closed for serial in self.serials))

    def open_serial(self, **options):
        serial = SerialFixture()
        self.serials.append(serial)
        self.open_options.append(options)
        return serial

    @staticmethod
    def wait(predicate):
        deadline = monotonic() + 1.5
        while monotonic() < deadline:
            if (result := predicate()):
                return result
            sleep(0.002)
        raise AssertionError("worker did not reach expected condition")

    def opened(self):
        options_before = len(self.open_options)
        self.assertTrue(self.backend.set_connected(True))
        return self.wait(
            lambda: self.serials[-1] if len(self.serials) > options_before and self.serials[-1].writes else None,
        )

    def status(self, state):
        return self.wait(lambda: self.backend.snapshot()["link_state"] == state)

    def gateway(self):
        serial = self.opened()
        serial.put(packet("HELLO", 1, {"read_only": True}))
        self.status("SPP")
        return serial

    def test_late_read_only_client_observes_autonomous_mission_and_warehouse(self):
        serial = self.gateway()
        serial.put(packet("CONTROL_STATE", 2, {
            "boot_mode": "AUTO", "task_session_id": "cycle", "phase": "RUNNING", "commands": [],
        }))
        box = {"id": "A11", "x": 1.2, "y": 2.0, "yaw": -1.5,
               "depth_m": 0.7, "width_m": 0.44, "survey_confirmed": True}
        serial.put(packet("SNAPSHOT", 3, {
            "ros_connected": True, "mission": {"state": "NAV_SLOT", "completed": 1},
            "warehouse": [box], "warehouse_layout": {"verified": True, "zones": [box]},
            "pose": [0.0, 0.0, -0.52], "scan": [[0.25, 1.8]],
            "scan_state": "OK", "scan_frame": "map",
        }))
        self.status("ONLINE")
        snapshot = self.backend.snapshot()
        self.assertEqual(snapshot["control"]["boot_mode"], "FALLBACK")
        self.assertEqual(snapshot["control"]["commands"], [])
        self.assertEqual(snapshot["mission"]["completed"], 1)
        self.assertEqual(snapshot["warehouse"][0]["yaw"], box["yaw"])
        self.assertEqual(snapshot["warehouse_layout"]["zones"][0]["depth_m"], box["depth_m"])
        self.assertEqual(snapshot["pose"], (0.0, 0.0, -0.52))
        self.assertEqual(snapshot["scan"], [(0.25, 1.8)])
        self.assertEqual((snapshot["scan_state"], snapshot["scan_frame"]), ("OK", "map"))
        self.assertFalse(self.backend.request("RESET", task_session_id="cycle", home_confirmed=True)["ok"])

    def test_app_commands_require_negotiation_fresh_state_and_current_task(self):
        serial = self.opened()
        nonce = "0123456789abcdef"
        serial.put(packet("HELLO", 1, {"read_only": True, "control_nonce": nonce}))
        self.wait(lambda: len(serial.writes) == 2)
        hello = json.loads(serial.writes[-1])
        self.assertEqual((hello["type"], hello["data"]["nonce"]), ("APP_READY", nonce))
        serial.put(packet("CONTROL_STATE", 2, {
            "boot_mode": "WAITING", "task_session_id": "current", "phase": "WAITING",
            "remaining_s": 97.5, "commands": ["START"],
        }))
        self.wait(lambda: self.backend.snapshot()["control"].get("remaining_s") == 97.5)
        self.assertFalse(self.backend.request("START", task_session_id="current")["ok"])
        serial.put(packet("CONTROL_STATE", 3, {
            "boot_mode": "APP", "task_session_id": "current", "phase": "STARTING",
            "start_blocker": "Chờ /robot_task/status.", "commands": ["STOP"],
        }))
        self.wait(lambda: self.backend.snapshot()["control"].get("start_blocker"))
        self.assertFalse(self.backend.request("START", task_session_id="current")["ok"])
        serial.put(packet("CONTROL_STATE", 4, {
            "boot_mode": "APP", "task_session_id": "current", "phase": "READY",
            "commands": ["START", "STOP", "RESET"], "start_empty_confirmation_required": True,
        }))
        self.wait(lambda: "START" in self.backend.snapshot()["control"]["commands"])
        self.assertFalse(self.backend.request("STOP", task_session_id="stale")["ok"])
        self.assertFalse(self.backend.request("RESET", task_session_id="current")["ok"])
        self.assertFalse(self.backend.request("START", task_session_id="current")["ok"])
        reply = self.backend.request("START", task_session_id="current", empty_confirmed=True)
        self.assertTrue(reply["ok"])
        self.wait(lambda: len(serial.writes) == 3)
        sent = json.loads(serial.writes[-1])["data"]
        self.assertEqual(sent["request_id"], reply["request_id"])
        self.assertIs(sent["empty_confirmed"], True)
        serial.put(packet("ACK", 5, {"request_id": reply["request_id"], "command": "START",
                                      "status": "ACCEPTED", "message": "Accepted"}))
        self.wait(lambda: self.backend.snapshot()["control_result"])
        serial.put(packet("CONTROL_STATE", 6, {
            "boot_mode": "FALLBACK", "task_session_id": "current", "phase": "RUNNING",
            "commands": ["START", "STOP", "RESET"],
        }))
        self.wait(lambda: self.backend.snapshot()["control"]["boot_mode"] == "FALLBACK")
        self.assertFalse(self.backend.request("START", task_session_id="current")["ok"])
        self.assertIn("STOP", self.backend.snapshot()["control"]["commands"])
        self.now += GATEWAY_TTL + 0.5
        self.assertFalse(self.backend.request("STOP", task_session_id="current")["ok"])

    def test_keeps_last_stock_on_partial_snapshot_and_clears_on_reset(self):
        serial = self.opened()
        serial.put(packet("HELLO", 1, {"read_only": True}))
        serial.put(packet("CONTROL_STATE", 2, {
            "boot_mode": "APP", "task_session_id": "mission-a", "phase": "RUNNING",
        }))
        confirmed = {
            "ros_connected": True,
            "warehouse": [{"id": "A11", "physical": "OCCUPIED", "updated_at": "2026-11-22T00:00:00Z"}],
            "warehouse_layout": {"zones": [], "frame": "map"},
        }
        serial.put(packet("SNAPSHOT", 3, confirmed))
        self.wait(lambda: bool(self.backend.snapshot()["warehouse"]))
        self.assertFalse(self.backend.snapshot()["warehouse_stale"])
        serial.put(packet("SNAPSHOT", 4, {"ros_connected": True, "reason": "partial"}))
        self.wait(lambda: self.backend.snapshot()["reason"] == "partial")
        cached = self.backend.snapshot()
        self.assertEqual(cached["warehouse"][0]["physical"], "OCCUPIED")
        self.assertEqual(cached["warehouse"][0]["updated_at"], "2026-11-22T00:00:00Z")
        self.assertEqual(cached["warehouse_layout"]["frame"], "map")
        self.assertTrue(cached["warehouse_stale"])

        serial.put(packet("SNAPSHOT", 5, confirmed))
        self.wait(lambda: not self.backend.snapshot()["warehouse_stale"])
        serial.put(packet("SNAPSHOT", 6, {"ros_connected": True, "warehouse": []}))
        self.wait(lambda: not self.backend.snapshot()["warehouse"])
        serial.put(packet("SNAPSHOT", 7, confirmed))
        self.wait(lambda: bool(self.backend.snapshot()["warehouse"]))
        serial.put(packet("CONTROL_STATE", 8, {
            "boot_mode": "APP", "task_session_id": "mission-a", "phase": "RESETTING",
        }))
        self.wait(lambda: self.backend.snapshot()["control"].get("phase") == "RESETTING")
        self.assertEqual(self.backend.snapshot()["warehouse"], [])

    def test_app_open_retries_a_windows_port_error(self):
        attempts = []

        def open_after_error(**options):
            attempts.append(options)
            if len(attempts) == 1:
                raise OSError("Windows không mở được COM6")
            return self.open_serial(**options)

        self.backend._serial_factory = open_after_error
        self.assertTrue(self.backend.set_connected(True, retry=True))
        self.status("ERROR")
        self.wait(lambda: not self.backend._thread.is_alive())
        self.now += RECONNECT_INTERVAL + 0.2
        self.backend.advance(RECONNECT_INTERVAL + 0.2)
        new_serial = self.wait(lambda: self.serials[-1] if self.serials else None)
        self.wait(lambda: new_serial.writes)
        new_serial.put(b"PONG\n")
        self.status("SPP")
        self.backend.set_connected(False)
        self.wait(lambda: new_serial.closed)
        self.now += 10.0
        self.backend.advance(10.0)
        self.assertEqual(len(attempts), 2)

    def test_offline_and_only_ping_can_be_queued(self):
        state = self.backend.snapshot()
        self.assertFalse(state["connected"])
        self.assertFalse(state["ros_connected"])
        self.assertFalse(state["snapshot_received"])
        self.assertIsNone(state["snapshot_age_seconds"])
        self.assertIsNone(state["mode"])
        self.assertIsNone(state["pose"])
        self.assertEqual(state["nodes"], [])
        self.assertEqual(state["pallets"], [])
        self.assertFalse(self.backend.request("PING")["ok"])
        self.assertFalse(self.backend.set_port("other"))
        self.assertTrue(self.backend.set_port("com7"))
        serial = self.opened()
        self.assertEqual(self.open_options[0]["port"], "COM7")
        self.assertFalse(self.backend.set_port("COM6"))
        for command in ("START", "STOP", "RESET", "SET_MODE", "RESTART_NODE", "GET_SNAPSHOT"):
            with self.subTest(command=command):
                self.assertFalse(self.backend.request(command, on=True)["ok"])
        self.assertEqual(serial.writes, [b"PING\n"])

    def test_fragmented_legacy_pong_and_manual_round_trip(self):
        serial = self.opened()
        serial.put(b"info about robot\r\nPO")
        self.assertFalse(self.backend.snapshot()["connected"])
        serial.put(b"NG\r\n")
        self.status("SPP")
        self.assertTrue(self.backend.snapshot()["connected"])
        self.assertFalse(self.backend.snapshot()["ros_connected"])
        self.assertTrue(self.backend.snapshot()["link_open"])
        reply = self.backend.request("PING")
        self.assertEqual(reply["status"], "ACCEPTED")
        self.assertFalse(self.backend.request("PING")["ok"])
        self.wait(lambda: len(serial.writes) == 2)
        self.now += 0.124
        serial.put(b"PONG\n")
        self.wait(lambda: self.backend.snapshot()["ping_result"])
        state = self.backend.snapshot()
        self.assertEqual(state["ping_result"]["status"], "PONG")
        self.assertEqual(state["ping_result"]["request_id"], reply["request_id"])
        self.assertAlmostEqual(state["ping_ms"], 124)
        self.assertEqual(serial.writes, [b"PING\n", b"PING\n"])

    def test_initial_pong_timeout_keeps_com_open_and_probes_again(self):
        serial = self.opened()
        self.now += PING_TIMEOUT + 0.2
        self.status("WAITING")
        state = self.backend.snapshot()
        self.assertFalse(state["connected"])
        self.assertTrue(state["link_open"])
        self.assertFalse(serial.closed)
        self.assertEqual(serial.writes, [b"PING\n"])
        self.now += LEGACY_PING_INTERVAL
        self.wait(lambda: len(serial.writes) == 2)
        serial.put(b"PONG\n")
        self.status("SPP")
        self.assertEqual(len(self.open_options), 1)

    def test_reset_after_oversize_line(self):
        lines = _Lines()
        self.assertEqual(list(lines.feed(b"x" * MAX_LINE)), [])
        self.assertEqual(list(lines.feed(b"PONG\nPO")), [])
        self.assertEqual(list(lines.feed(b"NG\r\nX\n")), [b"PONG", b"X"])

    def test_gateway_needs_valid_read_only_handshake_and_fresh_snapshot(self):
        serial = self.opened()
        serial.put(
            packet("SNAPSHOT", 2, {"ros_connected": True})
            + packet("HELLO", 1, {"read_only": False})
            + packet("HELLO", 1, {"read_only": True}, version=2)
            + packet("HELLO", 1, {"read_only": True}).replace(b'{\"read_only\": true}', b'{\"read_only\": false, \"read_only\": true}')
        )
        self.wait(lambda: serial.in_waiting == 0)
        self.assertEqual(self.backend.snapshot()["link_state"], "CONNECTING")
        good = packet("HELLO", 1, {"read_only": True})
        serial.put(good[:31])
        serial.put(good[31:] + packet("SNAPSHOT", 2, {"ros_connected": True}, session="other"))
        self.status("SPP")
        serial.put(packet("SNAPSHOT", 2, {
            "ros_connected": True, "readiness": "RUNNING", "carrying": True,
            "mission": {"state": "NAV_WAREHOUSE", "total": 2, "pallet_id": "P2"},
            "pallets": [{"id": "P2", "kind": "B"}, {"kind": "A"}],
            "nodes": [{"id": "task", "restartable": True}],
            "connected": True, "map": {"fake": True}, "start": {"resumes_mission": True},
        }))
        self.status("ONLINE")
        data = self.backend.snapshot()
        self.assertTrue(data["ros_connected"])
        self.assertTrue(data["snapshot_received"])
        self.assertFalse(data["snapshot_stale"])
        self.assertEqual(data["snapshot_age_seconds"], 0.0)
        self.assertEqual(data["mission"]["state"], "NAV_WAREHOUSE")
        self.assertEqual(data["pallets"][0]["kind"], "B")
        self.assertEqual(len(data["pallets"]), 1)
        self.assertFalse(data["nodes"][0]["restartable"])
        self.assertFalse(data["start"]["resumes_mission"])
        self.assertIsNone(data["map"])
        self.assertTrue(data["carrying"])

        self.now += SNAPSHOT_TTL - 0.5
        serial.put(packet("HEARTBEAT", 3, {"ros_connected": True}))
        self.wait(lambda: serial.in_waiting == 0)
        sleep(0.02)
        self.now += 0.8
        self.status("SPP")
        stale = self.backend.snapshot()
        self.assertTrue(stale["snapshot_stale"])
        self.assertAlmostEqual(stale["snapshot_age_seconds"], SNAPSHOT_TTL + 0.3)
        self.assertFalse(stale["ros_connected"])
        self.assertEqual(stale["mission"]["total"], 2)

        serial.put(packet("SNAPSHOT", 4, {"ros_connected": False}))
        self.status("ONLINE")
        self.assertFalse(self.backend.snapshot()["ros_connected"])
        self.now += GATEWAY_TTL + 0.1
        self.status("STALE")
        frozen = self.backend.snapshot()
        self.assertTrue(frozen["snapshot_stale"])
        self.assertTrue(frozen["link_open"])
        self.assertFalse(frozen["control"]["commands"])
        self.assertFalse(serial.closed)
        serial.put(packet("SNAPSHOT", 5, {"ros_connected": True, "readiness": "RUNNING"}))
        self.status("ONLINE")
        self.assertTrue(self.backend.snapshot()["ros_connected"])
        self.assertFalse(self.backend.snapshot()["snapshot_stale"])
        self.assertEqual(len(self.open_options), 1)

    def test_map_chunks_decode_atomically_clear_and_do_not_leak_across_reconnect(self):
        serial = self.gateway()
        serial.put(packet("SNAPSHOT", 2, {"ros_connected": True, "map_revision": 4}))
        self.status("ONLINE")
        meta = {
            "origin": [-2.0, 1.0], "origin_yaw": 0.0, "frame": "map", "resolution": 0.05,
            "revision": 4, "width": 2, "height": 2, "chunks": 2,
        }
        compressed = base64.b64encode(zlib.compress(bytes([255, 0, 67, 100]))).decode("ascii")
        serial.put(packet("MAP_META", 3, meta) + packet("MAP_CHUNK", 4, {
            "revision": 4, "index": 1, "chunk": compressed[9:],
        }))
        self.wait(lambda: serial.in_waiting == 0)
        self.assertIsNone(self.backend.snapshot()["map"])
        serial.put(packet("MAP_CHUNK", 5, {
            "revision": 4, "index": 0, "chunk": compressed[:9],
        }))
        occupancy = self.wait(lambda: self.backend.snapshot()["map"])
        self.assertEqual(occupancy["cells"], (-1, 0, 67, 100))
        self.assertEqual(occupancy["revision"], ("a", 4))
        self.assertEqual(occupancy["origin"], (-2.0, 1.0))
        serial.put(packet("MAP_CLEAR", 6, {}))
        self.wait(lambda: self.backend.snapshot()["map"] is None)

        stale_blob = base64.b64encode(zlib.compress(bytes([0]) * 100_000)).decode("ascii")
        serial.put(packet("MAP_META", 7, {**meta, "revision": 5, "chunks": 1}) + packet("MAP_CHUNK", 8, {
            "revision": 5, "index": 0, "chunk": stale_blob,
        }))
        serial.put(packet("SNAPSHOT", 9, {"ros_connected": True, "mission": {"total": 9}}))
        self.wait(lambda: self.backend.snapshot()["mission"]["total"] == 9)
        self.assertIsNone(self.backend.snapshot()["map"])

        self.backend.close()
        self.wait(lambda: serial.closed)
        self.wait(lambda: not self.backend._thread.is_alive())
        renewed = self.opened()
        renewed.put(packet("HELLO", 1, {"read_only": True}, session="new"))
        self.status("SPP")
        self.assertFalse(self.backend.snapshot()["snapshot_received"])
        self.assertIsNone(self.backend.snapshot()["mission"]["total"])
        self.assertIsNone(self.backend.snapshot()["map"])

    def test_port_open_is_nonblocking_and_close_discards_late_results(self):
        from threading import Event

        gate = Event()
        entered = Event()
        serial = SerialFixture()

        def slow_open(**options):
            entered.set()
            if not gate.wait(1.5):
                raise OSError("test timeout")
            return serial

        backend = LiveBackend(serial_factory=slow_open)
        try:
            self.assertTrue(backend.set_connected(True))
            self.assertTrue(entered.wait(1.5))
            self.assertEqual(backend.snapshot()["link_state"], "CONNECTING")
            self.assertFalse(backend.snapshot()["link_open"])
            backend.close()
            self.assertEqual(backend.snapshot()["link_state"], "DISCONNECTED")
            self.assertFalse(backend.set_connected(True))
        finally:
            gate.set()
            backend.close()
            self.wait(lambda: serial.closed)
        self.assertEqual(serial.writes, [])
        self.assertFalse(backend.snapshot()["connected"])


if __name__ == "__main__":
    unittest.main()

