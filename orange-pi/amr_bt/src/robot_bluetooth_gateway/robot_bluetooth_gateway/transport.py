"""Single-client Bluetooth stream for telemetry and supervised commands."""
from __future__ import annotations

from array import array
from base64 import b64encode
from collections import deque
from datetime import datetime, timezone
from math import isfinite
from select import select
import json
import re
import socket
import time
from uuid import uuid4
import zlib

from .control import CONTROL_COMMANDS


PROTOCOL_VERSION = 1
MAX_LINE_BYTES = 65536
MAX_MAP_CELLS = 4_194_304
MAP_CHUNK_CHARS = 4096
MAX_MAP_CHUNKS = 1400
UPDATE_INTERVAL = 1.0
MAP_POLL_INTERVAL = 1.0
SOCKET_POLL_INTERVAL = 0.1

_ALLOWED_CELL_BYTES = bytes(range(101)) + b"\xff"
_LEGACY_PINGS = (b"PING", b"PING\r")
_MAX_PINGS = 32
_REQUEST_ID = re.compile(r"[0-9A-Za-z_.-]{1,80}\Z")
_APP_FRAME_LIMIT = 2048
_CONTROL_QUEUE_LIMIT = 8
_BOOT_MODES = ("WAITING", "APP", "FALLBACK")
_RESULTS = {"ACCEPTED", "COMPLETED"}
_SCAN_STATES = ("MISSING", "STALE", "NO_TF", "NO_POINTS", "OK")
_SNAPSHOT_KEYS = (
    "ros_connected", "readiness", "reason", "mode", "mission", "survey",
    "lift", "cargo", "carrying", "lidar_fault", "pallets", "warehouse", "nodes", "telemetry", "logs",
    "pose", "home", "goal", "path", "trajectory", "obstacles", "scan",
    "map_revision", "map_status", "sources", "warehouse_layout", "warehouse_stale", "scan_state", "scan_frame",
)
_MISSION_KEYS = {
    "mission", "survey", "pallets", "warehouse", "warehouse_layout", "warehouse_stale", "logs",
    "pose", "home", "goal", "path", "trajectory", "obstacles", "scan",
    "map_revision", "map_status", "scan_state", "scan_frame",
}


def _finite(value):
    return type(value) in (int, float) and isfinite(value)


def _map_packets(grid):
    """Encode one immutable occupancy sample; ROS -1 travels as signed int8."""
    width, height = grid.get("width"), grid.get("height")
    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        raise ValueError("Kích thước bản đồ không hợp lệ")
    cell_count = width * height
    if cell_count > MAX_MAP_CELLS:
        raise ValueError("Bản đồ vượt giới hạn 4.194.304 ô")

    revision = grid.get("revision")
    resolution = grid.get("resolution")
    origin = grid.get("origin")
    yaw = grid.get("origin_yaw")
    frame = grid.get("frame")
    if (
        type(revision) is not int or revision < 0
        or not _finite(resolution) or resolution <= 0
        or not isinstance(origin, (list, tuple)) or len(origin) != 2
        or not all(_finite(coordinate) for coordinate in origin)
        or not _finite(yaw)
        or not isinstance(frame, str) or not frame or len(frame) > 100
    ):
        raise ValueError("Metadata bản đồ không hợp lệ")

    cells = grid.get("cells")
    if not isinstance(cells, (bytes, list, tuple, array)) or len(cells) != cell_count:
        raise ValueError("Số ô bản đồ không khớp kích thước")
    raw = cells if isinstance(cells, bytes) else array("b", cells).tobytes()
    if raw.translate(None, _ALLOWED_CELL_BYTES):
        raise ValueError("Bản đồ có giá trị ô ngoài miền -1 và 0–100")
    encoded = b64encode(zlib.compress(raw, level=1)).decode("ascii")
    chunks = [
        encoded[offset:offset + MAP_CHUNK_CHARS]
        for offset in range(0, len(encoded), MAP_CHUNK_CHARS)
    ]
    if len(chunks) > MAX_MAP_CHUNKS:
        raise ValueError("Bản đồ nén vượt giới hạn truyền")
    packets = deque()
    packets.append(("MAP_META", {
        "revision": revision,
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": list(origin),
        "origin_yaw": yaw,
        "frame": frame,
        "chunks": len(chunks),
    }))
    packets.extend(
        ("MAP_CHUNK", {"revision": revision, "index": index, "chunk": chunk})
        for index, chunk in enumerate(chunks)
    )
    return packets


class _BoundedLines:
    def __init__(self, maximum):
        self._maximum = maximum
        self._line = bytearray()
        self._discard = False

    def lines(self, data):
        parts = data.split(b"\n")
        for index, part in enumerate(parts):
            if not self._discard:
                if len(self._line) + len(part) > self._maximum:
                    self._line.clear()
                    self._discard = True
                else:
                    self._line.extend(part)
            if index < len(parts) - 1:
                line = bytes(self._line) if not self._discard else None
                self._discard = False
                self._line.clear()
                if line:
                    yield line


class _PingReader(_BoundedLines):
    """Accept legacy PING and discard other input on telemetry-only links."""

    def __init__(self):
        super().__init__(len(b"PING\r"))

    def feed(self, data: bytes) -> int:
        return sum(line in _LEGACY_PINGS for line in self.lines(data))


def _identifier(value):
    return value if isinstance(value, str) and _REQUEST_ID.fullmatch(value) else None


def _control_state(value):
    if not isinstance(value, dict) or value.get("boot_mode") not in _BOOT_MODES:
        return None
    result = {
        "boot_mode": value["boot_mode"],
        "task_session_id": _identifier(value.get("task_session_id")),
        "stop_verified": value.get("stop_verified") is True,
        "commands": [],
    }
    for key in ("phase", "error", "start_blocker"):
        field = value.get(key)
        result[key] = field[:256] if isinstance(field, str) else None
    remaining = value.get("remaining_s")
    if type(remaining) in (int, float) and 0 <= remaining <= 3600:
        result["remaining_s"] = remaining
    commands = value.get("commands")
    if result["task_session_id"] and isinstance(commands, list):
        allowed = CONTROL_COMMANDS if result["boot_mode"] == "APP" else CONTROL_COMMANDS - {"START"}
        result["commands"] = sorted(allowed.intersection(command for command in commands if isinstance(command, str)))
    if "START" in result["commands"] and value.get("start_empty_confirmation_required") is True:
        result["start_empty_confirmation_required"] = True
    return result


class _Peer:
    def __init__(self, monitor, now, warn, control=None, client_id=None):
        self._monitor = monitor
        self._warn = warn
        self._session_id = uuid4().hex
        self._sequence = 0
        self._hello_pending = True
        self._poll_snapshot = now
        self._poll_map = now
        self._snapshot = None
        self._map_revision = None
        self._map_sent = False
        self._map_queue = deque()
        self._reader = _PingReader()
        self._pongs = 0
        self._control = control
        self._client_id = client_id
        self._nonce = uuid4().hex if control is not None and client_id else None
        self._app_reader = _BoundedLines(_APP_FRAME_LIMIT) if self._nonce else None
        self._app_ready = False
        self._app_confirmed = False
        self._poll_control = now
        self._control_state = {}
        self._control_input = deque()
        self._control_output = deque(maxlen=_CONTROL_QUEUE_LIMIT)
        self._task_session_id = None

    def receive(self, data):
        if self._app_reader is None:
            self._pongs = min(_MAX_PINGS, self._pongs + self._reader.feed(data))
            return
        for line in self._app_reader.lines(data):
            if line in _LEGACY_PINGS:
                self._pongs = min(_MAX_PINGS, self._pongs + 1)
            else:
                self._receive_app_frame(line)

    def _receive_app_frame(self, line):
        try:
            envelope = json.loads(line)
        except (ValueError, RecursionError):
            return
        if (
            not isinstance(envelope, dict) or type(envelope.get("v")) is not int
            or envelope["v"] != PROTOCOL_VERSION or envelope.get("session_id") != self._session_id
            or not isinstance(envelope.get("data"), dict)
        ):
            return
        data = envelope["data"]
        kind = envelope.get("type")
        if kind == "APP_READY" and data.get("nonce") == self._nonce and not self._app_ready:
            self._app_ready = True
            self._poll_control = 0
            return
        if kind != "REQUEST":
            return
        request_id = _identifier(data.get("request_id"))
        task_session_id = _identifier(data.get("task_session_id"))
        command = data.get("command")
        if request_id is None or not isinstance(command, str) or command not in CONTROL_COMMANDS:
            return
        request = {
            "request_id": request_id,
            "command": command,
            "task_session_id": task_session_id,
            "home_confirmed": data.get("home_confirmed") is True,
        }
        if command == "START" and data.get("empty_confirmed") is True:
            request["empty_confirmed"] = True
        if not self._app_confirmed or self._control_state.get("boot_mode") not in _BOOT_MODES:
            self._reply(request, "ERROR", "Phiên Bluetooth chưa được cấp quyền điều khiển")
        elif command == "STOP" and task_session_id == self._task_session_id:
            while self._control_input:
                pending = self._control_input.popleft()
                self._reply(pending, "ERROR", "Yêu cầu chờ xử lý đã nhường ưu tiên cho STOP")
            self._control_input.append(request)
        elif len(self._control_input) < _CONTROL_QUEUE_LIMIT:
            self._control_input.append(request)
        else:
            self._reply(request, "ERROR", "Hàng đợi lệnh Bluetooth đang đầy")

    def _reply(self, request, status, message):
        kind = "ACK" if status in _RESULTS else "ERROR"
        self._control_output.append((kind, {
            "request_id": request["request_id"],
            "command": request["command"],
            "status": status,
            "message": message,
        }))

    def _update_control(self, response):
        previous_reset = self._control_state.get("phase") == "RESETTING"
        state = _control_state(response.get("state")) if isinstance(response, dict) else None
        if state is None:
            self._control_state = {
                **self._control_state, "commands": [], "stop_verified": False,
                "error": "Đang chờ bộ giám sát trên Orange Pi",
            }
            return
        reset = state["phase"] == "RESETTING"
        task_session_id = state["task_session_id"]
        set_session = getattr(self._monitor, "set_control_session", None)
        if set_session is not None:
            set_session(task_session_id, reset)
        if ((task_session_id and self._task_session_id and task_session_id != self._task_session_id)
                or (reset and not previous_reset)):
            self._snapshot = None
            self._poll_snapshot = 0
            self._map_revision = None
            self._map_queue.clear()
            self._poll_map = 0
            if self._map_sent:
                self._map_sent = False
                self._control_output.append(("MAP_CLEAR", {}))
        if task_session_id:
            self._task_session_id = task_session_id
        if not self._app_confirmed:
            state["commands"] = []
        self._control_state = state

    def _poll_supervisor(self, now):
        self._poll_control = now + UPDATE_INTERVAL
        op = "app_ready" if self._app_ready else "state"
        details = {"client_id": self._client_id, "connection_id": self._session_id} if self._app_ready else {}
        response = self._control(op, details)
        if self._app_ready:
            self._app_confirmed = isinstance(response, dict) and response.get("authorized") is True
        self._update_control(response)
        return self._frame("CONTROL_STATE", self._control_state)

    def _forward_request(self, request):
        command = request["command"]
        if request["task_session_id"] != self._task_session_id or self._task_session_id is None:
            self._reply(request, "ERROR", "Phiên nhiệm vụ đã thay đổi, hãy đồng bộ lại")
            return
        if command not in self._control_state.get("commands", ()):
            self._reply(request, "ERROR", "Lệnh chưa khả dụng trong trạng thái hiện tại")
            return
        if command == "RESET" and not request["home_confirmed"]:
            self._reply(request, "ERROR", "Cần xác nhận robot đã được đưa về HOME")
            return
        response = self._control("request", {
            **request, "client_id": self._client_id, "connection_id": self._session_id,
        })
        self._update_control(response)
        reply = response.get("reply") if isinstance(response, dict) else None
        if isinstance(reply, dict) and reply.get("request_id") == request["request_id"]:
            status = _identifier(reply.get("status")) or "ERROR"
            message = reply.get("message")
            self._reply(request, status, message[:256] if isinstance(message, str) else "")
        else:
            self._reply(request, "UNKNOWN", "Chưa xác minh được bộ giám sát đã nhận lệnh")
        self._poll_control = 0

    def ready(self, now):
        return (
            self._hello_pending
            or self._pongs
            or self._control_input
            or self._control_output
            or (self._control is not None and now >= self._poll_control)
            or self._snapshot is not None
            or bool(self._map_queue)
            or now >= min(self._poll_snapshot, self._poll_map)
        )

    def next_frame(self, now):
        if self._hello_pending:
            self._hello_pending = False
            data = {"read_only": True}
            if self._nonce:
                data["control_nonce"] = self._nonce
            return self._frame("HELLO", data)
        if self._control_input:
            self._forward_request(self._control_input.popleft())
        if self._control_output:
            kind, data = self._control_output.popleft()
            return self._frame(kind, data)
        if self._control is not None and now >= self._poll_control:
            return self._poll_supervisor(now)
        if self._pongs:
            self._pongs -= 1
            return b"PONG\n"
        if now >= self._poll_snapshot:
            self._poll_snapshot = now + UPDATE_INTERVAL
            current = self._monitor.snapshot()
            self._snapshot = {key: current[key] for key in _SNAPSHOT_KEYS if key in current}
            if self._control_state.get("phase") == "RESETTING":
                for key in _MISSION_KEYS:
                    self._snapshot.pop(key, None)
            return self._frame("HEARTBEAT", {"ros_connected": self._snapshot.get("ros_connected") is True})
        if self._snapshot is not None:
            pending = self._snapshot
            self._snapshot = None
            try:
                return self._frame("SNAPSHOT", pending)
            except (ValueError, TypeError, OverflowError) as error:
                self._warn(f"Bỏ snapshot ROS không thể truyền: {error}")
                fallback = {
                    "ros_connected": pending.get("ros_connected") is True,
                    "reason": "Snapshot ROS vượt giới hạn hoặc có giá trị không hợp lệ",
                }
                if pending.get("scan_state") in _SCAN_STATES:
                    fallback["scan_state"] = pending["scan_state"]
                    if pending.get("scan_frame") == "map":
                        fallback["scan_frame"] = "map"
                    scan = pending.get("scan")
                    if isinstance(scan, list) and len(scan) <= 256:
                        try:
                            return self._frame("SNAPSHOT", {**fallback, "scan": scan})
                        except (ValueError, TypeError, OverflowError):
                            pass
                return self._frame("SNAPSHOT", fallback)

        if now >= self._poll_map:
            self._poll_map = now + MAP_POLL_INTERVAL
            grid = None if self._control_state.get("phase") == "RESETTING" else self._monitor.latest_map()
            if grid is None:
                self._map_revision = None
                self._map_queue.clear()
                return self._clear_map()
            if not self._map_queue:
                revision = grid.get("revision")
                if revision != self._map_revision:
                    self._map_revision = revision
                    try:
                        self._map_queue = _map_packets(grid)
                    except (ValueError, TypeError, OverflowError) as error:
                        self._warn(f"Bỏ bản đồ ROS không thể truyền: {error}")
                        return self._clear_map()

        if self._map_queue:
            message_type, payload = self._map_queue.popleft()
            self._map_sent = True
            return self._frame(message_type, payload)
        return b""

    def _clear_map(self):
        if self._map_sent:
            self._map_sent = False
            return self._frame("MAP_CLEAR", {})
        return b""

    def _frame(self, message_type, payload):
        sequence = self._sequence + 1
        frame = {
            "v": PROTOCOL_VERSION,
            "type": message_type,
            "session_id": self._session_id,
            "seq": sequence,
            "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "data": payload,
        }
        envelope = json.dumps(frame, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        if len(envelope) > MAX_LINE_BYTES:
            raise ValueError(f"Bản tin {message_type} vượt {MAX_LINE_BYTES} byte")
        self._sequence = sequence
        return envelope + b"\n"


def serve_peer(connection, monitor, stop, warn, control=None, client_id=None):
    """Serve a connected socket until EOF or shutdown, including split writes."""
    peer = _Peer(monitor, time.monotonic(), warn, control, client_id)
    pending = memoryview(b"")
    connection.setblocking(False)
    while not stop.is_set():
        now = time.monotonic()
        write = [connection] if pending or peer.ready(now) else []
        incoming, outgoing, _ = select([connection], write, [], SOCKET_POLL_INTERVAL)
        if incoming:
            try:
                data = connection.recv(4096)
            except BlockingIOError:
                data = None
            if data == b"":
                return
            if data:
                peer.receive(data)
        if outgoing:
            if not pending:
                pending = memoryview(peer.next_frame(time.monotonic()))
            if pending:
                try:
                    sent = connection.send(pending)
                except BlockingIOError:
                    continue
                if sent == 0:
                    return
                pending = pending[sent:]


def open_rfcomm_listener(channel):
    """Bind a configured, already advertised BlueZ SPP channel on Linux."""
    if type(channel) is not int or not 1 <= channel <= 30:
        raise ValueError("Kênh RFCOMM phải nằm trong khoảng 1–30")
    if not hasattr(socket, "AF_BLUETOOTH") or not hasattr(socket, "BTPROTO_RFCOMM"):
        raise OSError("Python trên máy này không có AF_BLUETOOTH/RFCOMM")
    listener = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    try:
        listener.bind(("00:00:00:00:00:00", channel))
        listener.listen(1)
        listener.settimeout(SOCKET_POLL_INTERVAL)
        return listener
    except BaseException:
        listener.close()
        raise


def serve_listener(listener, monitor, stop, logger, control=None):
    """Accept one telemetry client at a time and permit reconnection."""
    while not stop.is_set():
        try:
            client, _ = listener.accept()
        except TimeoutError:
            continue
        with client:
            logger.info("Đã kết nối một máy khách RFCOMM")
            try:
                serve_peer(client, monitor, stop, logger.warning, control)
            except OSError as error:
                if not stop.is_set():
                    logger.warning(f"Phiên RFCOMM đã kết thúc: {error}")
