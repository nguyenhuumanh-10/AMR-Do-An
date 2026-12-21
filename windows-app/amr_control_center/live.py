"""Windows telemetry and negotiated controls for a paired Bluetooth SPP port."""

from __future__ import annotations

import base64
import binascii
from copy import deepcopy
from dataclasses import dataclass, field
from datetime import datetime
import json
import math
import re
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4
import zlib


MAX_LINE = 65_536
MAX_CELLS = 4_194_304
MAX_CHUNKS = 1_400
MAX_CHUNK_LENGTH = 4_096
PING_TIMEOUT = 4.0
LEGACY_PING_INTERVAL = 5.0
GATEWAY_TTL = 4.5
SNAPSHOT_TTL = 4.5
CONNECT_TIMEOUT = 15.0
RECONNECT_INTERVAL = 3.0
READ_ONLY = "Kết nối robot thật chỉ đọc"
PORT_PATTERN = re.compile(r"COM[1-9][0-9]{0,4}")
READINESS = {
    "READY", "WAITING_DEVICE", "INITIALIZING", "RUNNING",
    "STOPPED", "RESETTING", "COMPLETE", "FAULT",
}
MISSION_TEXT = ("name", "stage", "state", "pallet_id", "kind", "destination")
MISSION_COUNTS = ("survey_detected", "total", "completed", "remaining", "count_a", "count_b")
ROW_TEXT = {
    "pallets": ("id", "kind", "state", "destination", "result"),
    "warehouse": ("id", "kind", "physical", "cargo", "incoming", "obstacle", "updated_at"),
    "nodes": ("id", "name", "label", "package", "state", "topic", "error", "lifecycle", "recovery", "scope"),
    "logs": ("time", "level", "node", "code", "message", "mission", "pallet", "destination", "recovery"),
}
FRAME_TYPES = {
    "HELLO", "HEARTBEAT", "SNAPSHOT", "MAP_META", "MAP_CHUNK", "MAP_CLEAR",
    "CONTROL_STATE", "ACK", "ERROR",
}
CONTROL_COMMANDS = ("START", "STOP", "RESET")


def _number(value):
    if type(value) is int:
        return value if abs(value) <= 10**15 else None
    if type(value) is float and math.isfinite(value) and abs(value) <= 10**15:
        return value
    return None


def _integer(value, minimum=0, maximum=2**53 - 1):
    if type(value) is int and minimum <= value <= maximum:
        return value
    return None


def _boolean(value):
    return value if type(value) is bool else None


def _text(value, max_length=512):
    return value[:max_length] if isinstance(value, str) else None


def _point(value, size=2):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        return None
    numbers = tuple(_number(item) for item in value)
    return numbers if None not in numbers else None


def _point_list(value):
    if not isinstance(value, list):
        return []
    return [point for item in value[:2048] if (point := _point(item)) is not None]


def _iso_time(value):
    if not isinstance(value, str) or len(value) > 48:
        return None
    try:
        datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    return value


def _scalar(value):
    if isinstance(value, str):
        return _text(value)
    if type(value) is bool:
        return value
    return _number(value)


def _rows(data, key):
    source = data.get(key)
    result = []
    if not isinstance(source, list):
        return result
    for item in source[:256]:
        if not isinstance(item, dict):
            continue
        row = {name: _text(item.get(name)) for name in ROW_TEXT[key]}
        if key == "logs":
            row["time"] = _iso_time(row["time"])
            if row["time"] is None or row["message"] is None:
                continue
        elif not row["id"]:
            continue
        if key in {"pallets", "warehouse"}:
            row.update(
                x=_number(item.get("x")), y=_number(item.get("y")), selected=_boolean(item.get("selected")),
            )
        if key == "pallets":
            row.update(locked=_boolean(item.get("locked")), elapsed=_number(item.get("elapsed")))
        if key == "warehouse":
            row.update({
                name: _number(item.get(name))
                for name in ("yaw", "depth_m", "width_m")
            })
            row["survey_confirmed"] = _boolean(item.get("survey_confirmed"))
        if key == "nodes":
            row.update(last_seen=_scalar(item.get("last_seen")), hz=_number(item.get("hz")), restartable=False)
        result.append(row)
    return result


def _warehouse_layout(data):
    if not isinstance(data, dict):
        return None
    zones = data.get("zones")
    zones = zones if isinstance(zones, list) else []
    return {
        "verified": _boolean(data.get("verified")),
        "frame": _text(data.get("frame"), 128),
        "source": _text(data.get("source"), 128),
        "zones": [
            {
                "id": _text(zone.get("id"), 48),
                **{name: _number(zone.get(name)) for name in ("x", "y", "yaw", "depth_m", "width_m")},
            }
            for zone in zones[:16] if isinstance(zone, dict)
        ],
    }


def _control_state(data):
    mode = data.get("boot_mode")
    if mode == "AUTO":
        mode = "FALLBACK"
    if mode not in ("WAITING", "APP", "FALLBACK"):
        return None
    task_id = _text(data.get("task_session_id"), 128)
    offered = data.get("commands")
    allowed = CONTROL_COMMANDS if mode == "APP" else ("STOP", "RESET")
    return {
        "boot_mode": mode,
        "task_session_id": task_id,
        "phase": _text(data.get("phase"), 96),
        "commands": [command for command in allowed if command in offered]
        if task_id and isinstance(offered, list) else [],
        "error": _text(data.get("error")),
        "start_blocker": _text(data.get("start_blocker"), 224),
        "start_empty_confirmation_required": (
            mode == "APP" and data.get("start_empty_confirmation_required") is True
        ),
        "stop_verified": data.get("stop_verified") is True,
        "remaining_s": _number(data.get("remaining_s")),
    }


def _clean_snapshot(data):
    mission = data.get("mission")
    mission = mission if isinstance(mission, dict) else {}
    telemetry = data.get("telemetry")
    telemetry = telemetry if isinstance(telemetry, dict) else {}
    mode = _text(data.get("mode"))
    readiness = _text(data.get("readiness"))
    scan_state = data.get("scan_state")
    return {
        "mode": mode if mode in {"AUTO", "MANUAL"} else None,
        "readiness": readiness if readiness in READINESS else None,
        "reason": _text(data.get("reason")),
        "mission": {
            **{key: _text(mission.get(key)) for key in MISSION_TEXT},
            **{key: _integer(mission.get(key)) for key in MISSION_COUNTS},
            "surveying": _boolean(mission.get("surveying")),
            "elapsed": _number(mission.get("elapsed")),
        },
        "lift": _text(data.get("lift")),
        "cargo": _text(data.get("cargo")),
        "carrying": _boolean(data.get("carrying")),
        "lidar_fault": _boolean(data.get("lidar_fault")),
        **{key: _rows(data, key) for key in ROW_TEXT},
        "warehouse_layout": _warehouse_layout(data.get("warehouse_layout")),
        "warehouse_stale": data.get("warehouse_stale") is True,
        "telemetry": {_text(key, 128): _scalar(value) for key, value in list(telemetry.items())[:256]},
        "pose": _point(data.get("pose"), 3),
        "home": _point(data.get("home")),
        "goal": _point(data.get("goal")),
        "scan_state": scan_state if scan_state in ("MISSING", "STALE", "NO_TF", "NO_POINTS", "OK") else None,
        "scan_frame": _text(data.get("scan_frame"), 64),
        **{key: _point_list(data.get(key)) for key in ("path", "trajectory", "obstacles", "scan")},
    }


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key")
        result[key] = value
    return result


def _invalid_constant(value):
    raise ValueError(f"invalid JSON constant: {value}")


def _frame(line):
    try:
        frame = json.loads(
            line.decode("utf-8"), object_pairs_hook=_unique_object, parse_constant=_invalid_constant,
        )
    except (UnicodeError, ValueError, RecursionError):
        return None
    if not isinstance(frame, dict):
        return None
    if _integer(frame.get("v"), 1, 1) is None:
        return None
    frame_type = frame.get("type")
    session_id = frame.get("session_id")
    seq = _integer(frame.get("seq"), 1)
    data = frame.get("data")
    if not isinstance(frame_type, str) or frame_type not in FRAME_TYPES:
        return None
    if not isinstance(session_id, str) or not 1 <= len(session_id) <= 128 or not session_id.isascii():
        return None
    if seq is None or _iso_time(frame.get("ts")) is None or not isinstance(data, dict):
        return None
    return frame_type, session_id, seq, data


class _Lines:
    def __init__(self):
        self._buffer = bytearray()
        self._discard = False

    def feed(self, data):
        start = 0
        while start < len(data):
            end = data.find(b"\n", start)
            piece = data[start:] if end == -1 else data[start:end]
            if len(self._buffer) + len(piece) > MAX_LINE:
                self._buffer.clear()
                self._discard = True
            if not self._discard:
                self._buffer.extend(piece)
            if end == -1:
                break
            if not self._discard:
                yield bytes(self._buffer).removesuffix(b"\r")
            self._buffer.clear()
            self._discard = False
            start = end + 1


@dataclass
class _Map:
    metadata: dict
    count: int
    chunks: dict[int, str] = field(default_factory=dict)

    @classmethod
    def from_wire(cls, data, session_id):
        revision = _integer(data.get("revision"))
        width = _integer(data.get("width"), 1, MAX_CELLS)
        height = _integer(data.get("height"), 1, MAX_CELLS)
        count = _integer(data.get("chunks"), 1, MAX_CHUNKS)
        resolution = _number(data.get("resolution"))
        origin = _point(data.get("origin"))
        yaw = _number(data.get("origin_yaw"))
        frame = _text(data.get("frame"), 128)
        if None in (revision, width, height, count, resolution, origin, yaw) or not frame:
            return None
        if width * height > MAX_CELLS or resolution <= 0 or resolution > 100:
            return None
        return cls({
            "revision": (session_id, revision), "source_revision": revision,
            "width": width, "height": height, "resolution": resolution,
            "origin": origin, "origin_yaw": yaw, "frame": frame,
        }, count)

    def add(self, data):
        if _integer(data.get("revision")) != self.metadata["source_revision"]:
            return False
        index = _integer(data.get("index"), 0, self.count - 1)
        chunk = data.get("chunk")
        if index is None or not isinstance(chunk, str) or not 1 <= len(chunk) <= MAX_CHUNK_LENGTH:
            return False
        if not chunk.isascii() or index in self.chunks:
            return False
        self.chunks[index] = chunk
        return len(self.chunks) == self.count

    def decode(self):
        limit = self.metadata["width"] * self.metadata["height"]
        try:
            packed = base64.b64decode("".join(self.chunks[index] for index in range(self.count)), validate=True)
            decompressor = zlib.decompressobj()
            cells = decompressor.decompress(packed, max_length=limit + 1)
        except (ValueError, zlib.error, binascii.Error):
            return None
        if len(cells) != limit or not decompressor.eof or decompressor.unused_data:
            return None
        if any(value != 255 and value > 100 for value in cells):
            return None
        return {**self.metadata, "cells": tuple(-1 if value == 255 else value for value in cells)}


@dataclass
class _Ping:
    request_id: str | None = None
    sent_at: float | None = None


@dataclass
class _Link:
    port: str
    started: float
    stop: Event = field(default_factory=Event)
    opened: bool = False
    error: str | None = None
    ping: _Ping | None = field(default_factory=_Ping)
    ping_ms: float | None = None
    ping_error: str | None = None
    ping_result: dict | None = None
    pong_at: float | None = None
    next_probe_at: float = 0.0
    gateway_id: str | None = None
    sequence: int = 0
    gateway_at: float | None = None
    ros_reported: bool = False
    snapshot_at: float | None = None
    data: dict = field(default_factory=lambda: _clean_snapshot({}))
    map: dict | None = None
    map_waiting: _Map | None = None
    control: dict | None = None
    control_at: float | None = None
    control_nonce: str | None = None
    ready_nonce: str | None = None
    outgoing: list = field(default_factory=list)
    pending_controls: dict = field(default_factory=dict)
    control_result: dict | None = None


def _serial_factory(**options):
    from serial import Serial

    return Serial(**options)


def _recent(timestamp, now, ttl):
    return timestamp is not None and now - timestamp <= ttl


class LiveBackend:
    """Send robot commands only in an authenticated, fresh app session."""

    is_live = True

    def __init__(self, port="COM6", *, serial_factory=None, clock=monotonic):
        if not isinstance(port, str) or not PORT_PATTERN.fullmatch(port.strip().upper()):
            raise ValueError("Cổng COM không hợp lệ")
        self._port = port.strip().upper()
        self._serial_factory = serial_factory or _serial_factory
        self._clock = clock
        self._lock = Lock()
        self._link: _Link | None = None
        self._thread: Thread | None = None
        self._request_number = 0
        self._retry = False
        self._wanted = False
        self._retry_at = 0.0

    @staticmethod
    def available_ports():
        try:
            from serial.tools.list_ports import comports

            return sorted({
                entry.device.upper() for entry in comports()
                if PORT_PATTERN.fullmatch(entry.device.upper())
            }, key=lambda port: int(port[3:]))
        except (ImportError, OSError):
            return []

    def set_port(self, port):
        if not isinstance(port, str) or not PORT_PATTERN.fullmatch(port.strip().upper()):
            return False
        port = port.strip().upper()
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return port == self._port
            if port != self._port:
                self._link = None
                self._port = port
        return True

    def set_connected(self, connected, *, retry=None):
        with self._lock:
            link = self._link
            if retry is not None:
                self._retry = bool(retry)
            self._wanted = bool(connected)
            if not connected:
                if link is not None:
                    self._complete_ping(link, error="Đã ngắt cổng Bluetooth")
                    link.stop.set()
                    link.error = None
                return True
            if self._thread is not None and self._thread.is_alive():
                return link is not None and not link.stop.is_set() and link.error is None
            self._open_link()
            return True

    def _open_link(self):
        now = self._clock()
        link = _Link(self._port, now)
        self._retry_at = now + RECONNECT_INTERVAL
        self._link = link
        self._thread = Thread(
            target=self._run, args=(link,), daemon=True, name="amr-bluetooth-spp",
        )
        self._thread.start()

    def close(self):
        self.set_connected(False)

    def advance(self, seconds):
        """Retry the selected port while the operator wants an active link."""
        with self._lock:
            if (self._retry and self._wanted and self._clock() >= self._retry_at
                    and (self._thread is None or not self._thread.is_alive())):
                self._open_link()

    def request(self, command, **payload):
        with self._lock:
            self._request_number += 1
            request_id = f"BT{self._request_number:05d}"
            answer = {"request_id": request_id, "command": command}
            link = self._link
            if command != "PING":
                if command not in CONTROL_COMMANDS or not self._can_control(link, command):
                    return {**answer, "ok": False, "status": "ERROR", "message": READ_ONLY}
                task_id = link.control["task_session_id"]
                home_confirmed = payload.get("home_confirmed") is True
                empty_confirmed = payload.get("empty_confirmed") is True
                if (command == "START" and link.control.get("start_empty_confirmation_required")
                        and not empty_confirmed):
                    return {**answer, "ok": False, "status": "ERROR", "message": "Cần xác nhận bàn nâng trống"}
                if payload.get("task_session_id") != task_id or (command == "RESET" and not home_confirmed):
                    return {**answer, "ok": False, "status": "ERROR", "message": "Phiên đã đổi hoặc chưa xác nhận HOME"}
                if any(item["command"] == command for item in link.pending_controls.values()):
                    return {**answer, "ok": False, "status": "ERROR", "message": "Đang chờ phản hồi lệnh trước"}
                if command == "STOP":
                    link.outgoing = [item for item in link.outgoing if item[0] != "REQUEST"]
                request_id = uuid4().hex
                data = {"request_id": request_id, "command": command, "task_session_id": task_id}
                if command == "RESET":
                    data["home_confirmed"] = True
                elif command == "START" and empty_confirmed:
                    data["empty_confirmed"] = True
                link.pending_controls[request_id] = {**data, "deadline": self._clock() + 8.0}
                link.outgoing.append(("REQUEST", data))
                return {**data, "ok": True, "status": "ACCEPTED", "message": "Đang chờ xác nhận từ Pi"}
            if link is None or not self._running(link) or not link.opened:
                return {**answer, "ok": False, "status": "ERROR", "message": "Chưa mở được cổng Bluetooth"}
            if link.ping is not None:
                return {**answer, "ok": False, "status": "ERROR", "message": "Đang chờ phản hồi PING trước"}
            link.ping = _Ping(request_id)
            link.ping_error = None
            return {**answer, "ok": True, "status": "ACCEPTED", "message": "Đang chờ PONG"}

    def _can_control(self, link, command):
        now = self._clock()
        return bool(
            link and self._running(link) and link.opened and link.ready_nonce
            and _recent(link.gateway_at, now, GATEWAY_TTL)
            and link.control and _recent(link.control_at, now, GATEWAY_TTL)
            and command in link.control["commands"]
        )

    def _running(self, link):
        return link is self._link and not link.stop.is_set() and not link.error

    def _run(self, link):
        serial_port = None
        lines = _Lines()
        try:
            serial_port = self._serial_factory(
                port=link.port, baudrate=115200, timeout=0.15, write_timeout=0.75,
            )
            with self._lock:
                if not self._running(link):
                    return
                link.opened = True
            while self._next_iteration(link, serial_port):
                chunk = serial_port.read(min(max(serial_port.in_waiting, 1), 4096))
                for line in lines.feed(chunk):
                    self._receive(link, line)
        except (ImportError, OSError, ValueError) as error:
            with self._lock:
                if self._running(link):
                    link.error = f"Không mở được hoặc đã mất {link.port}: {error}"
                    self._complete_ping(link, error=link.error)
        finally:
            try:
                if serial_port is not None:
                    serial_port.close()
            except OSError:
                pass
            finally:
                with self._lock:
                    link.opened = False

    def _next_iteration(self, link, serial_port):
        now = self._clock()
        with self._lock:
            if not self._running(link):
                return False
            if link.ping is not None and link.ping.sent_at is not None and now - link.ping.sent_at > PING_TIMEOUT:
                self._complete_ping(link, error="Hết thời gian chờ PONG")
            if (
                link.ping is None and now >= link.next_probe_at
                and not _recent(link.gateway_at, now, GATEWAY_TTL)
            ):
                link.ping = _Ping()
            send = link.ping is not None and link.ping.sent_at is None
            if send:
                link.ping.sent_at = now
                link.next_probe_at = now + LEGACY_PING_INTERVAL
            for request_id, command in list(link.pending_controls.items()):
                if now >= command["deadline"]:
                    del link.pending_controls[request_id]
                    link.control_result = {
                        "request_id": request_id, "command": command["command"],
                        "ok": False, "status": "ERROR",
                        "message": "Chưa xác minh được kết quả từ Pi",
                    }
            wire = None
            if link.outgoing:
                kind, data = link.outgoing.pop(0)
                if kind != "REQUEST" or (
                    data["request_id"] in link.pending_controls
                    and self._can_control(link, data["command"])
                    and data["task_session_id"] == link.control["task_session_id"]
                ):
                    wire = json.dumps({
                        "v": 1, "type": kind, "session_id": link.gateway_id, "data": data,
                    }, separators=(",", ":")).encode() + b"\n"
        if send:
            if serial_port.write(b"PING\n") != len(b"PING\n"):
                raise OSError("Chưa gửi đủ bản tin PING")
        if wire is not None and serial_port.write(wire) != len(wire):
            raise OSError("Chưa gửi đủ bản tin điều khiển")
        return True

    @staticmethod
    def _queue_ready(link, data):
        nonce = data.get("control_nonce")
        if isinstance(nonce, str) and 16 <= len(nonce) <= 128 and nonce.isascii():
            link.control_nonce = nonce
            if link.ready_nonce != nonce:
                link.outgoing.append(("APP_READY", {"nonce": nonce}))
                link.ready_nonce = nonce

    def _complete_ping(self, link, *, error=None, at=None):
        ping = link.ping
        if ping is None:
            return
        if error is None and (ping.sent_at is None or at is None):
            return
        link.ping = None
        link.ping_error = error
        if error is None:
            link.pong_at = at
            link.ping_ms = round(max(0, at - ping.sent_at) * 1000, 1)
        if ping.request_id is not None:
            link.ping_result = {
                "request_id": ping.request_id, "command": "PING",
                "ok": error is None, "status": "PONG" if error is None else "ERROR",
                "message": error or f"PONG · {link.ping_ms:.1f} ms",
                "ping_ms": link.ping_ms if error is None else None,
            }

    def _receive(self, link, line):
        now = self._clock()
        if now < link.started:
            return
        if line == b"PONG":
            with self._lock:
                if self._running(link):
                    self._complete_ping(link, at=now)
            return
        frame = _frame(line)
        if frame is None:
            return
        kind, session_id, seq, data = frame
        complete = None
        with self._lock:
            if not self._running(link):
                return
            if kind == "HELLO":
                nonce = data.get("control_nonce")
                authorized = (
                    data.get("read_only") is False and isinstance(nonce, str)
                    and 16 <= len(nonce) <= 128 and nonce.isascii()
                )
                if ((data.get("read_only") is not True and not authorized)
                        or seq != 1 or session_id == link.gateway_id):
                    return
                link.gateway_id = session_id
                link.sequence = seq
                link.gateway_at = now
                link.ros_reported = False
                link.snapshot_at = None
                link.data = _clean_snapshot({})
                link.map = link.map_waiting = None
                link.control = link.control_at = link.control_nonce = link.ready_nonce = None
                link.outgoing.clear()
                link.pending_controls.clear()
                link.control_result = None
                self._queue_ready(link, data)
                return
            if session_id != link.gateway_id or seq <= link.sequence:
                return
            link.sequence = seq
            if kind == "CONTROL_STATE":
                control = _control_state(data)
                if control is not None:
                    began_reset = control["phase"] == "RESETTING" and (
                        not link.control or link.control["phase"] != "RESETTING"
                    )
                    new_task = (link.control and link.control["task_session_id"] is not None
                                and link.control["task_session_id"] != control["task_session_id"])
                    if began_reset or new_task:
                        link.map = link.map_waiting = None
                        link.snapshot_at = None
                        link.data = _clean_snapshot({})
                    link.control = control
                    link.control_at = link.gateway_at = now
                    self._queue_ready(link, data)
            elif kind in {"ACK", "ERROR"}:
                request_id = data.get("request_id")
                if not isinstance(request_id, str):
                    return
                pending = link.pending_controls.get(request_id)
                if pending is not None and data.get("command") == pending["command"]:
                    del link.pending_controls[request_id]
                    link.control_result = {
                        "request_id": request_id, "command": pending["command"],
                        "ok": kind == "ACK",
                        "status": _text(data.get("status")) or kind,
                        "message": _text(data.get("message")) or "",
                    }
            elif kind in {"HEARTBEAT", "SNAPSHOT"}:
                reported = _boolean(data.get("ros_connected"))
                if reported is None:
                    return
                link.gateway_at = now
                link.ros_reported = reported
                if kind == "SNAPSHOT":
                    link.snapshot_at = now
                    snapshot = _clean_snapshot(data)
                    if (not link.control or link.control["phase"] != "RESETTING") and (
                        "warehouse" not in data and link.data["warehouse"]
                    ):
                        snapshot["warehouse"] = link.data["warehouse"]
                        if "warehouse_layout" not in data:
                            snapshot["warehouse_layout"] = link.data["warehouse_layout"]
                        snapshot["warehouse_stale"] = True
                    link.data = snapshot
                    if "map_revision" in data and data["map_revision"] is None:
                        link.map = link.map_waiting = None
            elif kind == "MAP_CLEAR":
                link.map = link.map_waiting = None
            elif kind == "MAP_META":
                link.map_waiting = _Map.from_wire(data, session_id)
            elif kind == "MAP_CHUNK" and link.map_waiting is not None and link.map_waiting.add(data):
                complete = link.map_waiting
                link.map_waiting = None
        if complete is not None:
            decoded = complete.decode()
            with self._lock:
                if decoded is not None and self._running(link):
                    link.map = decoded

    def _link_status(self, link, now):
        if link is None:
            return "DISCONNECTED", "Chọn cổng Bluetooth SPP rồi kết nối."
        if link.stop.is_set():
            return "DISCONNECTED", "Đã ngắt cổng Bluetooth."
        if link.error:
            return "ERROR", link.error
        if not link.opened:
            if now - link.started > CONNECT_TIMEOUT:
                return "CONNECTING", f"Windows vẫn đang mở {link.port}. Có thể ngắt và thử lại."
            return "CONNECTING", f"Đang mở {link.port}…"
        if _recent(link.gateway_at, now, GATEWAY_TTL):
            if _recent(link.snapshot_at, now, SNAPSHOT_TTL):
                return "ONLINE", "Đã nhận dữ liệu thật từ Gateway."
            return "SPP", "Đã nhận Gateway. Đang chờ dữ liệu trạng thái."
        if link.gateway_id is not None:
            return "STALE", f"{link.port} vẫn mở. Đang chờ dữ liệu mới từ Gateway."
        if _recent(link.pong_at, now, LEGACY_PING_INTERVAL + PING_TIMEOUT):
            return "SPP", "PING/PONG thành công. Đang chờ Gateway gửi dữ liệu ROS 2."
        if link.ping_error:
            return "WAITING", f"{link.port} vẫn mở. Đang chờ Pi phản hồi."
        return "CONNECTING", f"Đã mở {link.port}. Đang chờ PONG hoặc Gateway."

    def snapshot(self):
        with self._lock:
            link = self._link
            now = self._clock()
            state, detail = self._link_status(link, now)
            data = deepcopy(link.data) if link else _clean_snapshot({})
            control = dict(link.control) if link and link.control else {}
            control["commands"] = [
                command for command in CONTROL_COMMANDS if self._can_control(link, command)
            ]
            snapshot_received = link is not None and link.snapshot_at is not None
            # Occupancy cells are immutable tuples, so large maps are shared between refreshes.
            occupancy = None if link is None or link.map is None else dict(link.map)
            return {
                **data,
                "reason": data["reason"] or detail,
                "connected": state in {"SPP", "ONLINE"},
                "ros_connected": state == "ONLINE" and link.ros_reported,
                "link_open": bool(link and self._running(link) and link.opened),
                "link_state": state, "link_detail": detail, "port": self._port,
                "snapshot_received": snapshot_received,
                "snapshot_stale": snapshot_received and state != "ONLINE",
                "snapshot_age_seconds": max(0.0, now - link.snapshot_at) if snapshot_received else None,
                "gateway_read_only": bool(link and link.gateway_id is not None and state in {"SPP", "ONLINE"}
                                          and not control["commands"]),
                "control": control,
                "control_stale": bool(link and link.control and not _recent(link.control_at, now, GATEWAY_TTL)),
                "control_result": dict(link.control_result) if link and link.control_result else None,
                "start": {"blocked_reason": READ_ONLY, "resumes_mission": False},
                "ping_pending": bool(link and self._running(link) and link.ping is not None),
                "ping_ms": link.ping_ms if link else None,
                "ping_error": link.ping_error if link else None,
                "ping_result": dict(link.ping_result) if link and link.ping_result else None,
                "map": occupancy,
            }

