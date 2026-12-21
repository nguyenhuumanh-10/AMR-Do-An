import json
import random
from threading import Event
import unittest
from unittest.mock import patch
from array import array
from base64 import b64decode
import zlib

from robot_bluetooth_gateway.transport import (
    MAP_CHUNK_CHARS,
    MAX_LINE_BYTES,
    _Peer,
    _PingReader,
    _map_packets,
    serve_peer,
)


class MonitorFixture:
    def __init__(self, *, grid=None, payload=None):
        self.grid = grid
        self.payload = {"ros_connected": True, "mission": {"state": "SURVEY"}} if payload is None else payload

    def snapshot(self):
        return self.payload

    def latest_map(self):
        return self.grid


def occupancy(width, height, cells, revision=13):
    return {
        "revision": revision,
        "width": width,
        "height": height,
        "resolution": 0.05,
        "origin": [1.25, -3.0],
        "origin_yaw": 0.0,
        "frame": "map",
        "cells": cells,
    }


class ReadOnlyTransportTests(unittest.TestCase):
    def peer(self, monitor):
        notices = []
        return _Peer(monitor, now=0.0, warn=notices.append), notices

    def test_ping_reader_handles_splits_and_discards_every_other_line(self):
        reader = _PingReader()
        self.assertEqual(reader.feed(b"PI"), 0)
        self.assertEqual(reader.feed(b"NG\nSTART\n{\"command\":\"STOP\"}\nPING\r\n"), 2)
        self.assertEqual(reader.feed(b"x" * 100_000), 0)
        self.assertEqual(reader.feed(b"PING\nPING \nPING\n"), 1)

    def test_map_packets_preserve_signed_occupancy_and_metadata(self):
        grid = occupancy(2, 2, bytes([255, 0, 50, 100]))
        encoded = list(_map_packets(grid))
        metadata = encoded[0][1]
        self.assertEqual(metadata["revision"], 13)
        self.assertEqual(metadata["origin"], [1.25, -3.0])
        self.assertEqual(metadata["frame"], "map")
        self.assertEqual(metadata["chunks"], len(encoded) - 1)
        text = "".join(chunk["chunk"] for _, chunk in encoded[1:])
        self.assertEqual(array("b", zlib.decompress(b64decode(text))).tolist(), [-1, 0, 50, 100])

    def test_ping_and_latest_state_take_precedence_between_map_chunks(self):
        values = random.Random(2026).choices(range(101), k=10000)
        peer, notices = self.peer(MonitorFixture(grid=occupancy(100, 100, values)))
        start = json.loads(peer.next_frame(0))
        self.assertEqual(start["type"], "HELLO")
        self.assertEqual(start["data"], {"read_only": True})
        self.assertEqual(start["v"], 1)
        self.assertEqual(start["seq"], 1)
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "HEARTBEAT")
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "SNAPSHOT")
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "MAP_META")
        first_chunk = json.loads(peer.next_frame(0))
        self.assertEqual(first_chunk["data"]["index"], 0)

        peer.receive(b"RESET\nPING\n")
        self.assertEqual(peer.next_frame(1), b"PONG\n")
        heartbeat = json.loads(peer.next_frame(1))
        self.assertEqual(heartbeat["type"], "HEARTBEAT")
        self.assertEqual(heartbeat["seq"], first_chunk["seq"] + 1)
        self.assertEqual(heartbeat["session_id"], start["session_id"])
        self.assertEqual(json.loads(peer.next_frame(1))["type"], "SNAPSHOT")
        second_chunk = json.loads(peer.next_frame(1))
        self.assertEqual(second_chunk["data"]["index"], 1)
        self.assertLessEqual(len(second_chunk["data"]["chunk"]), MAP_CHUNK_CHARS)
        self.assertFalse(notices)

    def test_map_disappearance_clears_previous_map(self):
        monitor = MonitorFixture(grid=occupancy(1, 1, [-1]))
        peer, _ = self.peer(monitor)
        self.assertEqual([json.loads(peer.next_frame(0))["type"] for _ in range(5)], [
            "HELLO", "HEARTBEAT", "SNAPSHOT", "MAP_META", "MAP_CHUNK",
        ])
        monitor.grid = None
        self.assertEqual(json.loads(peer.next_frame(1))["type"], "HEARTBEAT")
        self.assertEqual(json.loads(peer.next_frame(1))["type"], "SNAPSHOT")
        self.assertEqual(json.loads(peer.next_frame(1))["type"], "MAP_CLEAR")
        self.assertEqual(peer.next_frame(1), b"")

    def test_invalid_map_does_not_block_telemetry(self):
        peer, notices = self.peer(MonitorFixture(grid=occupancy(1, 1, [127])))
        self.assertEqual([json.loads(peer.next_frame(0))["type"] for _ in range(3)], [
            "HELLO", "HEARTBEAT", "SNAPSHOT",
        ])
        self.assertEqual(peer.next_frame(0), b"")
        self.assertEqual(len(notices), 1)
        self.assertEqual(json.loads(peer.next_frame(1))["type"], "HEARTBEAT")

    def test_oversized_snapshot_is_replaced_by_a_bounded_unavailable_status(self):
        peer, notices = self.peer(MonitorFixture(payload={"ros_connected": True, "reason": "á" * MAX_LINE_BYTES}))
        peer.next_frame(0)
        peer.next_frame(0)
        fallback = peer.next_frame(0)
        self.assertLess(len(fallback), MAX_LINE_BYTES)
        self.assertEqual(json.loads(fallback)["type"], "SNAPSHOT")
        self.assertEqual(json.loads(fallback)["seq"], 3)
        self.assertIn("vượt giới hạn", json.loads(fallback)["data"]["reason"])
        self.assertEqual(len(notices), 1)

    def test_scan_and_projection_frame_survive_snapshot_size_fallback(self):
        scan = [[2.2, 1.1]]
        peer, _ = self.peer(MonitorFixture(payload={
            "ros_connected": True, "scan": scan, "scan_frame": "map", "scan_state": "OK",
            "reason": "á" * MAX_LINE_BYTES,
        }))
        peer.next_frame(0)
        peer.next_frame(0)
        projection = json.loads(peer.next_frame(0))["data"]
        self.assertEqual(
            (projection["scan"], projection["scan_frame"], projection["scan_state"]),
            (scan, "map", "OK"),
        )

    def test_connected_stream_transmits_ping_and_telemetry_with_partial_writes(self):
        stop = Event()
        warnings = []

        class PartialStream:
            def __init__(self):
                self.incoming = [b"PI", b"NG\n"]
                self.outgoing = bytearray()
                self.blocking = True

            def setblocking(self, enabled):
                self.blocking = enabled

            def recv(self, _size):
                return self.incoming.pop(0) if self.incoming else b""

            def send(self, pending):
                sent = min(17, len(pending))
                self.outgoing.extend(pending[:sent])
                return sent

        stream = PartialStream()

        def available(readers, writers, _errors, _timeout):
            finished = stream.outgoing.count(b"\n") == 4
            return readers if stream.incoming or finished else [], writers, []

        with patch("robot_bluetooth_gateway.transport.select", side_effect=available):
            serve_peer(stream, MonitorFixture(), stop, warnings.append)
        self.assertFalse(stream.blocking)
        lines = stream.outgoing.splitlines()
        self.assertIn(b"PONG", lines)
        kinds = [json.loads(line)["type"] for line in lines if line != b"PONG"]
        self.assertEqual(kinds, ["HELLO", "HEARTBEAT", "SNAPSHOT"])
        self.assertFalse(warnings)


class SupervisedTransportTests(unittest.TestCase):
    def frame(self, hello, kind, data):
        return json.dumps({
            "v": 1, "session_id": hello["session_id"], "type": kind, "data": data,
        }).encode() + b"\n"

    def test_late_legacy_client_monitors_running_mission_without_command_authority(self):
        monitor = MonitorFixture(payload={
            "ros_connected": True, "mission": {"state": "NAV_SLOT"},
            "warehouse": [{"id": "A11", "physical": "OCCUPIED"}],
        })
        operations = []

        def control(op, data):
            operations.append(op)
            return {"state": {"boot_mode": "FALLBACK", "phase": "RUNNING", "task_session_id": "run-a",
                              "commands": ["STOP"]}}

        peer = _Peer(monitor, 0, lambda msg: self.fail(msg), control)
        hello = json.loads(peer.next_frame(0))
        self.assertNotIn("control_nonce", hello["data"])
        state = json.loads(peer.next_frame(0))["data"]
        self.assertEqual(state["boot_mode"], "FALLBACK")
        self.assertEqual(state["commands"], [])
        peer.receive(self.frame(hello, "REQUEST", {
            "request_id": "late-1", "command": "STOP", "task_session_id": "run-a",
        }))
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "HEARTBEAT")
        snapshot = json.loads(peer.next_frame(0))["data"]
        self.assertEqual(snapshot["mission"]["state"], "NAV_SLOT")
        self.assertEqual(snapshot["warehouse"][0]["physical"], "OCCUPIED")
        self.assertEqual(operations, ["state"])

    def test_approved_late_app_can_stop_current_task_and_cannot_start(self):
        calls = []

        def control(op, data):
            calls.append((op, data))
            state = {"boot_mode": "FALLBACK", "phase": "RUNNING",
                     "commands": ["STOP", "START", "RESET"], "task_session_id": "run-b"}
            response = {"state": state, "authorized": op == "app_ready"}
            if op == "request":
                response["reply"] = {"request_id": data["request_id"], "status": "ACCEPTED"}
            return response

        client = "00:11:22:33:44:55"
        peer = _Peer(MonitorFixture(), 0, lambda msg: self.fail(msg), control, client)
        hello = json.loads(peer.next_frame(0))
        peer.receive(self.frame(hello, "APP_READY", {"nonce": "different-session"}))
        self.assertEqual(json.loads(peer.next_frame(0))["data"]["commands"], [])
        peer.receive(self.frame(hello, "APP_READY", {"nonce": hello["data"]["control_nonce"]}))
        self.assertEqual(json.loads(peer.next_frame(0))["data"]["commands"], ["RESET", "STOP"])
        peer.receive(self.frame(hello, "REQUEST", {
            "request_id": "move", "command": "START", "task_session_id": "run-b",
        }))
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "ERROR")
        request = {"request_id": "halt", "command": "STOP", "task_session_id": "old"}
        peer.receive(self.frame(hello, "REQUEST", request))
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "ERROR")
        request["task_session_id"] = "run-b"
        peer.receive(self.frame(hello, "REQUEST", request))
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "ACK")
        self.assertEqual([op for op, _ in calls], ["state", "app_ready", "request"])
        self.assertEqual(calls[-1][1]["client_id"], client)
        self.assertEqual(calls[-1][1]["connection_id"], hello["session_id"])

    def test_authorized_app_ready_claims_waiting_session_before_start_is_available(self):
        calls, mode = [], "WAITING"

        def control(op, data):
            nonlocal mode
            calls.append(op)
            if op == "app_ready":
                mode = "APP"
            state = {
                "boot_mode": mode, "phase": "READY" if mode == "APP" else "WAITING",
                "commands": ["START", "STOP"], "task_session_id": "run-c",
                "remaining_s": 120 if mode == "WAITING" else 0,
            }
            response = {"state": state, "authorized": op == "app_ready"}
            if op == "request":
                response["reply"] = {"request_id": data["request_id"], "status": "ACCEPTED"}
            return response

        peer = _Peer(MonitorFixture(), 0, lambda msg: self.fail(msg), control, "00:11:22:33:44:55")
        hello = json.loads(peer.next_frame(0))
        waiting = json.loads(peer.next_frame(0))["data"]
        self.assertEqual(waiting["remaining_s"], 120)
        self.assertEqual(waiting["commands"], [])
        peer.receive(self.frame(hello, "APP_READY", {"nonce": hello["data"]["control_nonce"]}))
        ready = json.loads(peer.next_frame(0))["data"]
        self.assertEqual(ready["boot_mode"], "APP")
        self.assertEqual(ready["commands"], ["START", "STOP"])
        peer.receive(self.frame(hello, "REQUEST", {
            "request_id": "start-current", "command": "START", "task_session_id": "run-c",
        }))
        self.assertEqual(json.loads(peer.next_frame(0))["type"], "ACK")
        self.assertEqual(calls, ["state", "app_ready", "request"])


if __name__ == "__main__":
    unittest.main()
