"""Deterministic, offline AMR scenarios for the Windows interface."""

from __future__ import annotations

from collections import deque
from copy import deepcopy
from datetime import datetime
from math import atan2, hypot, isfinite, pi

SCENARIOS = {
    "three": "3 pallet · có vật cản",
    "two": "2 pallet · kho trống",
    "empty": "0 pallet · không có nguồn",
}

_SOURCES = (
    ("P1", "A", 2.15, 5.45),
    ("P2", "B", 3.35, 1.25),
    ("P3", "A", 4.35, 5.25),
)
_SLOTS = (
    ("A11", "A", 8.35, 5.65),
    ("A21", "A", 9.55, 5.65),
    ("B11", "B", 8.35, 1.15),
    ("B21", "B", 9.55, 1.15),
)
_HOME = (0.8, 3.3)
_ORIGIN = (-1.0, -1.0)
_RESOLUTION = 0.25
_WIDTH, _HEIGHT = 48, 34
_LIFT_DOWN = "Đã hạ"
_LIFT_UP = "Đã nâng"
_STAGES = {
    "INIT": ("Khởi tạo hệ thống", 0.8),
    "HOME": ("Thiết lập HOME", 0.8),
    "SURVEY": ("Khảo sát pallet", 2.8),
    "SELECT": ("Lựa chọn mục tiêu", 0.45),
    "NAV_PICK": ("Di chuyển đến pallet", 1.8),
    "ALIGN_PICK": ("Tiếp cận và căn chỉnh", 0.7),
    "DOCK": ("Docking", 0.7),
    "LIFT": ("Nâng pallet", 0.8),
    "BACK_OUT": ("Lùi khỏi vị trí lấy", 0.65),
    "NAV_DROP": ("Vận chuyển đến kho", 2.5),
    "ALIGN_DROP": ("Căn chỉnh vị trí đặt hàng", 0.65),
    "LOWER": ("Hạ pallet", 0.8),
    "CONFIRM": ("Xác nhận hoàn thành", 0.55),
    "NEXT": ("Chuyển sang pallet tiếp theo", 0.4),
    "DONE": ("Hoàn thành toàn bộ nhiệm vụ", 0.0),
}
# These descriptors are used by the simulator only. Scope is a DEMO fixture.
_NODES = (
    ("base", "ESP32 Bridge", "robot_esp32_nav2_bridge", "robot_esp32_nav2_bridge", "/robot_base/status", 10.0, "base", None),
    ("lidar", "LiDAR LD14", "ldlidar_publisher_ld14", "ldlidar_ros2", "/scan", 8.0, "lidar", None),
    ("model", "Robot Model", "robot_state_publisher", "robot_model", "/tf_static", None, "model", None),
    ("iekf", "IEKF", "robot_iekf_odom", "robot_iekf", "/iekf/odom", 30.0, "iekf", None),
    ("slam", "SLAM Toolbox", "slam_toolbox", "slam_toolbox", "/map", 1.0, "slam", "Active"),
    ("vision", "YOLO Vision", "robot_vision", "robot_vision", "/vision/detections", 12.0, "vision", None),
    ("planner", "Nav2 Planner", "planner_server", "nav2_planner", "/plan", None, "nav2", "Active"),
    ("controller", "Nav2 Controller", "controller_server", "nav2_controller", "/cmd_vel", None, "nav2", "Active"),
    ("navigator", "BT Navigator", "bt_navigator", "nav2_bt_navigator", None, None, "nav2", "Active"),
    ("behavior", "Behavior Server", "behavior_server", "nav2_behaviors", None, None, "nav2", "Active"),
    ("docking", "Docking Server", "docking_server", "opennav_docking", None, None, "docking", "Active"),
    ("tasks", "Task Manager", "robot_task_manager", "robot_task_manager", "/robot_task/status", 2.0, "tasks", None),
    ("gateway", "Bluetooth Gateway", "robot_bluetooth_gateway", "robot_bluetooth_gateway", None, None, "gateway", None),
    ("supervisor", "System Supervisor", "amr_session_supervisor", "amr_bringup", None, None, "supervisor", None),
)
_LOCAL_ONLY = {"gateway", "supervisor"}
_GROUP_NAMES = {"nav2": "Nav2 · Planner, Controller, BT Navigator, Behavior"}
_SCAN = tuple((index * 0.25 - 0.5, edge) for index in range(45) for edge in (-0.55, 7.0))


def _stamp() -> str:
    return datetime.now().isoformat(timespec="seconds")


def _make_grid() -> tuple[int, ...]:
    cells = []
    for row in range(_HEIGHT):
        for column in range(_WIDTH):
            x = _ORIGIN[0] + column * _RESOLUTION
            y = _ORIGIN[1] + row * _RESOLUTION
            in_room = 0 <= x < 10.75 and -0.5 <= y < 7.25
            wall = x == 10.5 or y in (-0.5, 7.0) or (x == 0 and not 2.25 <= y <= 4.25)
            shelf = (
                (5.5 <= x <= 6.75 and (0.5 <= y <= 1.25 or 5.5 <= y <= 6.25))
                or (7.5 <= x <= 9.75 and y in (0.25, 6.25))
            )
            if not in_room:
                cells.append(-1)
            elif wall or shelf:
                cells.append(100)
            else:
                cells.append(0)
    return tuple(cells)


_FLOOR = _make_grid()
_UNKNOWN = (-1,) * (_WIDTH * _HEIGHT)


class DemoBackend:
    """Local simulator. Requests and telemetry never interact with a device."""

    def __init__(self, *, mode: str = "MANUAL", scenario: str = "three"):
        self.mode = mode if mode in ("MANUAL", "AUTO") else "MANUAL"
        self.scenario = scenario if scenario in SCENARIOS else "three"
        self.connected = True
        self._auto_inhibited = False
        self._clock = 0.0
        self._request_number = 0
        self._revision = 0
        self._logs = deque(maxlen=600)
        self._restart_pending = {}
        self._recovered = {}
        self._reset_pending = None
        self._fault = False
        self._lift = _LIFT_DOWN
        self._cargo = None
        self._warehouse = self._new_warehouse()
        self._clear_session(preview=True)
        self.readiness = "READY"
        self.reason = ("Mô phỏng sẵn sàng · AUTO sẽ tự chạy" if self.mode == "AUTO"
                       else "Mô phỏng sẵn sàng · chờ START")
        self._log("INFO", "Mô phỏng", "DEMO_READY", f"Kịch bản {SCENARIOS[self.scenario]}")

    @staticmethod
    def _new_warehouse() -> list[dict]:
        return [
            dict(id=slot_id, kind=kind, x=x, y=y, physical="UNKNOWN", selected=False,
                 cargo=None, incoming=None, obstacle=None, updated_at=None)
            for slot_id, kind, x, y in _SLOTS
        ]

    def _clear_session(self, *, preview: bool = False) -> None:
        self._phase = None
        self._paused = False
        self._mission_fault = None
        self._phase_elapsed = self._elapsed = self._pallet_started = 0.0
        self._survey_detected = None
        self._survey_final = False
        self._pallets = []
        self._current = self._destination = None
        self._v = self._w = 0.0
        self._pulse_count = 0
        self._pose = (*_HOME, 0.0)
        self._home = _HOME if preview else None
        self._goal = None
        self._path = []
        self._trajectory = []
        self._floor = _FLOOR if preview else _UNKNOWN
        self._revision += 1
        for slot in self._warehouse:
            slot["selected"] = False
            if slot["incoming"] != self._cargo:
                slot["incoming"] = None

    def _log(
        self, level: str, node: str, code: str, message: str,
        recovery: str | None = None, *, request_id: str | None = None, ok: bool | None = None,
    ) -> None:
        self._logs.append({
            "time": _stamp(), "level": level, "node": node, "code": code,
            "message": message, "recovery": recovery, "request_id": request_id, "ok": ok,
            "mission": "Sắp xếp hàng hóa" if self._phase else None,
            "pallet": self._current["id"] if self._current else self._cargo,
            "destination": self._destination["id"] if self._destination else None,
        })

    def _reply(self, command: str, ok: bool, message: str, **fields) -> dict:
        self._request_number += 1
        return {
            "request_id": f"D{self._request_number:04d}", "command": command,
            "ok": ok, "message": message, **fields,
        }

    def set_connected(self, connected: bool) -> None:
        """Toggle the virtual link while the robot fixture remains autonomous."""
        connected = bool(connected)
        if connected == self.connected:
            return
        self.connected = connected
        if connected:
            self._log("INFO", "Bluetooth mô phỏng", "DEMO_LINK_UP", "Đã đồng bộ trạng thái mô phỏng")
        else:
            self._log("WARN", "Bluetooth mô phỏng", "DEMO_LINK_DOWN", "Mất liên kết mô phỏng")

    def set_scenario(self, name: str) -> dict:
        if name not in SCENARIOS:
            return self._reply("SET_SCENARIO", False, "Kịch bản DEMO không hợp lệ")
        can_replace_scenario = (
            self.readiness not in ("RUNNING", "RESETTING")
            and not self._paused
            and self._cargo is None
            and self._lift == _LIFT_DOWN
            and not self._restart_pending
            and not self._fault
        )
        if not can_replace_scenario:
            return self._reply("SET_SCENARIO", False, "Cần hoàn tất nhiệm vụ hoặc RESET trước khi đổi kịch bản")
        self.scenario = name
        self._warehouse = self._new_warehouse()
        self._clear_session(preview=True)
        if self.readiness == "STOPPED":
            self.reason = f"Đã đổi kịch bản · {self._stopped_prompt()}"
        else:
            self._auto_inhibited = False
            self.readiness = "READY"
            self.reason = "Đã đổi kịch bản · chờ START"
        self._log("INFO", "Mô phỏng", "DEMO_SCENARIO", f"Kịch bản {SCENARIOS[name]}")
        if self._can_auto_start():
            self._start("AUTO sau khi đổi kịch bản")
        return self._reply("SET_SCENARIO", True, f"Đã tải kịch bản {SCENARIOS[name]}")

    def simulate_fault(self, active: bool) -> dict:
        if self._reset_pending:
            return self._reply("DEMO_FAULT", False, "Đang khởi tạo lại toàn bộ node mô phỏng")
        active = bool(active)
        if active == self._fault:
            return self._reply("DEMO_FAULT", True, "Trạng thái lỗi mô phỏng giữ nguyên")
        self._fault = active
        if active:
            self._hold("FAULT", "LiDAR mô phỏng mất dữ liệu · SLAM bị ảnh hưởng")
            self._log("ERROR", "ldlidar_publisher_ld14", "DEMO_NO_SCAN", "LiDAR mô phỏng mất /scan", "Khôi phục nguồn LiDAR trong Cài đặt")
        else:
            self._log("INFO", "ldlidar_publisher_ld14", "DEMO_SCAN_RECOVERED", "Đã nhận lại /scan mô phỏng")
            if self._mission_fault:
                self._hold("FAULT", self._mission_fault)
            else:
                self._hold("STOPPED", "Đã khôi phục LiDAR mô phỏng")
                self.reason += f" · {self._stopped_prompt()}"
        return self._reply("DEMO_FAULT", True, self.reason)


    def request(self, command: str, **payload) -> dict:
        if not self.connected:
            return self._reply(command, False, "Liên kết mô phỏng đã ngắt")
        if command == "PING":
            return self._reply(command, True, "PONG", status="PONG")
        if command == "GET_MODE":
            return self._reply(command, True, f"Chế độ mô phỏng {self.mode}", mode=self.mode)
        if command == "SET_MODE":
            return self._set_mode(payload.get("mode"))
        if command == "START":
            return self._request_start()
        if command == "STOP":
            return self._stop()
        if command == "RESET":
            return self._reset()
        if command == "RESTART_NODE":
            return self._restart(payload.get("node_id"))
        return self._reply(command, False, "Lệnh mô phỏng không được định nghĩa")

    def _set_mode(self, mode: str | None) -> dict:
        if mode not in ("AUTO", "MANUAL"):
            return self._reply("SET_MODE", False, "Chế độ phải là AUTO hoặc MANUAL")
        previous = self.mode
        self.mode = mode
        if previous != mode:
            self._log("INFO", "System Supervisor", "DEMO_MODE", f"Đã xác nhận chế độ mô phỏng {mode}")
            if self._can_auto_start():
                self._start("AUTO mô phỏng")
            elif self.readiness == "STOPPED" and not self._restart_pending:
                self.reason = f"Đã dừng mô phỏng · {self._stopped_prompt()}"
        return self._reply("SET_MODE", True, f"Đã lưu chế độ {mode} cho phiên DEMO", mode=mode)

    def _can_auto_start(self) -> bool:
        return (
            self.mode == "AUTO"
            and not self._auto_inhibited
            and self.readiness == "READY"
            and self._why_start_blocked() is None
        )

    def _why_start_blocked(self) -> str | None:
        if self.readiness == "RUNNING":
            return "Đã có nhiệm vụ mô phỏng đang thực hiện"
        if self._reset_pending or self._restart_pending:
            return "Chờ hoàn tất khởi tạo hoặc khôi phục mô phỏng"
        if self._fault:
            return "Cần khôi phục LiDAR mô phỏng"
        return self._mission_fault

    def _request_start(self) -> dict:
        if self.mode == "AUTO":
            return self._reply("START", False, "AUTO tự bắt đầu khi sẵn sàng. Lệnh START dùng ở MANUAL.")
        reason = self._why_start_blocked()
        if reason:
            return self._reply("START", False, reason)
        if self._paused:
            self._paused = False
            self.readiness = "RUNNING"
            self.reason = "Đã tiếp tục nhiệm vụ mô phỏng tại vị trí tạm dừng"
            self._log("INFO", "robot_task_manager", "DEMO_RESUMED", self.reason)
            return self._reply("START", True, self.reason)
        self._start("START mô phỏng")
        return self._reply("START", True, "Đã bắt đầu phiên mô phỏng mới")

    def _start(self, source: str) -> None:
        self._clear_session()
        self._auto_inhibited = False
        self.readiness = "RUNNING"
        self.reason = "Nhiệm vụ mô phỏng đang hoạt động"
        self._enter("INIT")
        self._log("INFO", "robot_task_manager", "DEMO_START", f"{source} · đã tạo phiên nhiệm vụ mới")

    def _hold(self, state: str, reason: str) -> None:
        self._auto_inhibited = True
        self._paused = not self._mission_fault and (self._paused or self.readiness == "RUNNING")
        self.readiness = state
        self.reason = reason
        self._v = self._w = 0.0

    def _stopped_prompt(self) -> str:
        if self.mode == "AUTO":
            if self._paused:
                return "chuyển MANUAL để tiếp tục hoặc RESET để chạy phiên mới"
            return "bấm RESET để chạy phiên mới"
        return "bấm START để tiếp tục tại chỗ" if self._paused else "chờ START"

    def _stop(self) -> dict:
        if self._reset_pending:
            self._hold("RESETTING", "Đã nhận STOP · hoàn tất khởi tạo rồi giữ trạng thái dừng")
        elif self._fault:
            self._hold("FAULT", "Đã dừng mô phỏng · cần khôi phục LiDAR")
        elif self._mission_fault:
            self._hold("FAULT", self._mission_fault)
        elif self.readiness != "COMPLETE":
            self._hold("STOPPED", "Đã dừng mô phỏng")
            self.reason += f" · {self._stopped_prompt()}"
        self._log("WARN", "System Supervisor", "DEMO_STOP_ACK",
                  "Đã xác nhận dừng điều hướng, docking và nâng hạ mô phỏng · NAV OFF")
        return self._reply("STOP", True, self.reason)

    def _reset(self) -> dict:
        if self._reset_pending or self._restart_pending:
            return self._reply("RESET", False, "Chờ hoàn tất khôi phục mô phỏng")
        self._hold("RESETTING", "Đang khởi tạo lại toàn bộ phiên và node mô phỏng")
        self._reset_pending = (self._clock + 0.9, self._request_number + 1)
        self._log("INFO", "System Supervisor", "DEMO_RESET_PENDING",
                  "Đã xác nhận dừng · đang khởi tạo lại toàn bộ phiên mô phỏng")
        self._cargo = None
        self._lift = _LIFT_DOWN
        self._warehouse = self._new_warehouse()
        self._fault = False
        self._recovered.clear()
        self._clear_session()
        self._auto_inhibited = False
        return self._reply("RESET", True, self.reason, status="ACCEPTED")

    @staticmethod
    def _scope_label(scope: str, label: str) -> str:
        if scope in _LOCAL_ONLY:
            return "Khôi phục cục bộ trên Orange Pi"
        return _GROUP_NAMES.get(scope, label)

    def _restart(self, node_id: str | None) -> dict:
        record = next((item for item in _NODES if item[0] == node_id), None)
        if record is None:
            return self._reply("RESTART_NODE", False, "Không có thành phần mô phỏng tương ứng")
        scope = record[6]
        name = self._scope_label(scope, record[1])
        if scope in _LOCAL_ONLY:
            return self._reply("RESTART_NODE", False, name)
        if scope in self._restart_pending or self._reset_pending:
            return self._reply("RESTART_NODE", False, "Thành phần đang khôi phục mô phỏng")
        self._hold("FAULT" if self._fault or self._mission_fault else "STOPPED",
                   f"Đã dừng · đang khôi phục {name}")
        self._restart_pending[scope] = (self._clock + 0.9, self._request_number + 1, name)
        self._log("WARN", record[2], "DEMO_RESTART_PENDING", f"Đã dừng và xác nhận yêu cầu khôi phục {name}")
        return self._reply("RESTART_NODE", True, f"Đã tiếp nhận restart {name}", status="ACCEPTED")

    def _finish_recovery(self) -> None:
        if self._reset_pending and self._clock >= self._reset_pending[0]:
            _, request_number = self._reset_pending
            self._reset_pending = None
            if self._auto_inhibited:
                self.readiness = "STOPPED"
                self.reason = f"Đã khởi tạo lại · giữ trạng thái dừng · {self._stopped_prompt()}"
            else:
                self.readiness = "READY"
                follow_up = "AUTO tự chạy phiên mới" if self.mode == "AUTO" else "chờ START"
                self.reason = f"Đã khởi tạo lại toàn bộ phiên mô phỏng · {follow_up}"
            self._log("INFO", "System Supervisor", "DEMO_RESET_ACK", self.reason,
                      request_id=f"D{request_number:04d}", ok=True)
            if self._can_auto_start():
                self._start("AUTO sau RESET")
        for scope, (due, request_number, name) in tuple(self._restart_pending.items()):
            if self._clock < due:
                continue
            del self._restart_pending[scope]
            if self._fault and scope in ("lidar", "slam"):
                self._log("ERROR", "System Supervisor", "DEMO_RESTART_FAILED",
                          f"{name} thiếu dữ liệu /scan", "Khôi phục nguồn LiDAR trong Cài đặt",
                          request_id=f"D{request_number:04d}", ok=False)
            else:
                self._recovered[scope] = _stamp()
                self._log("INFO", "System Supervisor", "DEMO_RESTART_ACK",
                          f"Đã xác minh {name} hoạt động trong DEMO",
                          request_id=f"D{request_number:04d}", ok=True)
        if not self._restart_pending and "đang khôi phục" in self.reason:
            if self._mission_fault:
                self.reason = self._mission_fault
            elif self._fault:
                self.reason = "LiDAR mô phỏng mất dữ liệu · SLAM bị ảnh hưởng"
            else:
                self.reason = f"Đã hoàn tất khôi phục mô phỏng · {self._stopped_prompt()}"

    def advance(self, seconds: float) -> None:
        """Advance virtual time by up to five seconds per client tick."""
        if not isinstance(seconds, (int, float)) or not isfinite(seconds) or seconds <= 0:
            return
        remaining = min(float(seconds), 5.0)
        if self._can_auto_start():
            self._start("AUTO lúc bật nguồn mô phỏng")
        while remaining > 1e-8:
            if self.readiness != "RUNNING":
                self._clock += remaining
                self._finish_recovery()
                return
            span = _STAGES[self._phase][1]
            step = min(remaining, span - self._phase_elapsed)
            self._clock += step
            self._elapsed += step
            self._phase_elapsed += step
            remaining -= step
            self._update_stage(self._phase_elapsed / span, step)
            if self._phase_elapsed + 1e-8 >= span:
                self._next_stage()


    def _survey_sources(self) -> list[tuple]:
        observations = {
            "three": (*_SOURCES, _SOURCES[1]),
            "two": _SOURCES[:2],
            "empty": (),
        }[self.scenario]
        stored = {slot["cargo"] for slot in self._warehouse if slot["cargo"]}
        unique = {
            item[0]: item for item in observations if item[0] not in stored
        }
        return sorted(unique.values(), key=lambda item: item[2])

    def _finish_survey(self) -> None:
        self._pallets = [
            dict(id=pallet_id, kind=kind, x=x, y=y, state="Chờ lấy",
                 selected=False, locked=False, destination=None, elapsed=None, result=None)
            for pallet_id, kind, x, y in self._survey_sources()
        ]
        self._survey_final = True
        self._survey_detected = len(self._pallets)
        self._floor = _FLOOR
        self._revision += 1
        for slot in self._warehouse:
            if slot["physical"] == "UNKNOWN":
                blocked = self.scenario == "three" and slot["id"] == "B11"
                slot.update(
                    physical="OBSTACLE" if blocked else "EMPTY",
                    obstacle="Vật cản trong kịch bản DEMO" if blocked else None,
                    updated_at=_stamp(),
                )
        self._log("INFO", "robot_task_manager", "DEMO_SURVEY_DONE", f"Đã xác nhận {len(self._pallets)} pallet nguồn hợp lệ")

    def _select_source(self) -> None:
        self._current = next((item for item in self._pallets if item["result"] is None), None)
        if self._current is None:
            self._enter("DONE")
            self._paused = False
            self.readiness = "COMPLETE"
            self.reason = "Nhiệm vụ mô phỏng đã hoàn thành"
            self._auto_inhibited = True
            self._log("INFO", "robot_task_manager", "DEMO_COMPLETE", self.reason)
            return
        self._destination = next((
            slot for slot in self._warehouse
            if slot["kind"] == self._current["kind"] and slot["physical"] == "EMPTY"
        ), None)
        if self._destination is None:
            self._current.update(state="Gặp lỗi", result="Kịch bản không có ô trống")
            self._mission_fault = "Kịch bản DEMO không có ô đích khả dụng · cần RESET"
            self._hold("FAULT", self._mission_fault)
            self._log("ERROR", "robot_task_manager", "DEMO_NO_SLOT", self.reason)
            return
        self._current.update(selected=True, locked=True, state="Đang khóa mục tiêu", destination=self._destination["id"])
        self._destination.update(selected=True, incoming=self._current["id"], updated_at=_stamp())
        self._pallet_started = self._elapsed
        self._enter("SELECT")
        self._log("INFO", "robot_task_manager", "DEMO_TARGET_SELECTED", f"Đã khóa {self._current['id']} → {self._destination['id']}")

    @staticmethod
    def _approach(x: float, y: float, distance: float) -> tuple[float, float]:
        return x, y - distance if y > 3.3 else y + distance

    def _set_path(self, *points: tuple[float, float]) -> None:
        for point in points:
            if not self._path or point != self._path[-1]:
                self._path.append(point)
        if len(self._path) > 1:
            self._goal = self._path[-1]

    def _enter(self, phase: str) -> None:
        self._phase = phase
        self._phase_elapsed = self._v = self._w = 0.0
        self._goal, self._path = None, []
        if not self._current:
            return
        x, y = self._current["x"], self._current["y"]
        position = self._pose[:2]
        if phase == "NAV_PICK":
            self._current["state"] = "Đang tiếp cận"
            self._set_path(position, (position[0], 3.3), (x, 3.3), self._approach(x, y, 0.8))
        elif phase == "ALIGN_PICK":
            self._set_path(position, self._approach(x, y, 0.35))
        elif phase == "DOCK":
            self._current["state"] = "Đang docking"
            self._set_path(position, (x, y))
        elif phase == "LIFT":
            self._current["state"] = "Đang nâng hàng"
            self._lift = "Đang nâng"
        elif phase == "BACK_OUT":
            self._set_path(position, self._approach(x, y, 0.8))
        elif phase == "NAV_DROP":
            self._current["state"] = "Đang vận chuyển"
            x, y = self._destination["x"], self._destination["y"]
            self._set_path(position, (position[0], 3.3), (x, 3.3), self._approach(x, y, 0.7))
        elif phase == "ALIGN_DROP":
            self._set_path(position, (self._destination["x"], self._destination["y"]))
        elif phase == "LOWER":
            self._current["state"] = "Đang hạ hàng"
            self._lift = "Đang hạ"

    def _update_stage(self, fraction: float, step: float) -> None:
        if self._current and self._current["result"] is None:
            self._current["elapsed"] = round(self._elapsed - self._pallet_started, 1)
        fraction = min(fraction, 1.0)
        if self._phase == "SURVEY":
            count = len(self._survey_sources())
            self._survey_detected = min(count, int(fraction * (count + 1)))
            columns = int(_WIDTH * fraction)
            masked = tuple(value if index % _WIDTH < columns else -1 for index, value in enumerate(_FLOOR))
            if masked != self._floor:
                self._floor = masked
                self._revision += 1
        if self._path:
            self._move_on_path(fraction, step)

    def _move_on_path(self, fraction: float, step: float) -> None:
        segments = [(a, b, hypot(b[0] - a[0], b[1] - a[1])) for a, b in zip(self._path, self._path[1:])]
        distance = fraction * sum(length for _, _, length in segments)
        for a, b, length in segments:
            if distance <= length + 1e-9:
                progress = min(distance / length, 1.0)
                x = a[0] + progress * (b[0] - a[0])
                y = a[1] + progress * (b[1] - a[1])
                yaw = atan2(b[1] - a[1], b[0] - a[0])
                old_x, old_y, old_yaw = self._pose
                if step > 1e-8:
                    travelled = hypot(x - old_x, y - old_y)
                    self._v = travelled / step
                    self._w = ((yaw - old_yaw + pi) % (2 * pi) - pi) / step
                    self._pulse_count += round(travelled * 720)
                self._pose = (x, y, yaw)
                if not self._trajectory or hypot(x - self._trajectory[-1][0], y - self._trajectory[-1][1]) >= 0.08:
                    self._trajectory.append((x, y))
                return
            distance -= length

    def _next_stage(self) -> None:
        if self._phase == "HOME":
            self._home = _HOME
            self._enter("SURVEY")
            self._survey_detected = 0
            self._set_path(_HOME, (4.9, 3.3), (2.5, 3.3))
        elif self._phase == "SURVEY":
            self._finish_survey()
            self._select_source()
        elif self._phase == "LIFT":
            self._lift = _LIFT_UP
            self._cargo = self._current["id"]
            self._enter("BACK_OUT")
        elif self._phase == "LOWER":
            self._lift = _LIFT_DOWN
            self._enter("CONFIRM")
        elif self._phase == "CONFIRM":
            self._confirm_placement()
            self._enter("NEXT")
        elif self._phase == "NEXT":
            self._current = self._destination = None
            self._select_source()
        else:
            sequence = {
                "INIT": "HOME", "SELECT": "NAV_PICK", "NAV_PICK": "ALIGN_PICK",
                "ALIGN_PICK": "DOCK", "DOCK": "LIFT", "BACK_OUT": "NAV_DROP",
                "NAV_DROP": "ALIGN_DROP", "ALIGN_DROP": "LOWER",
            }
            self._enter(sequence[self._phase])

    def _confirm_placement(self) -> None:
        self._destination.update(
            physical="OCCUPIED", selected=False, cargo=self._current["id"],
            incoming=None, updated_at=_stamp(),
        )
        self._current.update(
            selected=False, locked=False, state="Đã cất thành công",
            result="Task Manager DEMO đã xác nhận",
        )
        self._cargo = None
        self._log("INFO", "robot_task_manager", "DEMO_PLACEMENT_CONFIRMED", "Đã xác nhận đặt pallet thành công")


    def _mission(self) -> dict:
        total = len(self._pallets) if self._survey_final else None
        completed = None
        if self._survey_final:
            completed = sum(item["state"] == "Đã cất thành công" for item in self._pallets)
        return {
            "name": "Sắp xếp hàng hóa" if self._phase else None,
            "stage": _STAGES[self._phase][0] if self._phase else "Chờ nhiệm vụ",
            "state": f"DEMO_{self._phase}" if self._phase else "DEMO_IDLE",
            "pallet_id": self._current["id"] if self._current else None,
            "kind": self._current["kind"] if self._current else None,
            "destination": self._destination["id"] if self._destination else None,
            "surveying": self._phase == "SURVEY" and not self._survey_final,
            "survey_detected": self._survey_detected,
            "total": total,
            "completed": completed,
            "remaining": total - completed if self._survey_final else None,
            "count_a": sum(item["kind"] == "A" for item in self._pallets) if self._survey_final else None,
            "count_b": sum(item["kind"] == "B" for item in self._pallets) if self._survey_final else None,
            "elapsed": round(self._elapsed, 1) if self._phase else None,
        }

    def _nodes(self) -> list[dict]:
        now = _stamp()
        nodes = []
        for node_id, label, name, package, topic, hz, scope, lifecycle in _NODES:
            state, error = "Hoạt động", None
            recovery = self._recovered.get(scope)
            seen = now if topic and (hz is not None or node_id == "model") else None
            if self._reset_pending:
                state = "Đang khởi tạo"
                seen, hz = None, None
                lifecycle = "Unconfigured" if lifecycle else None
            elif scope in self._restart_pending:
                state, recovery = "Đang khôi phục", "Đã tiếp nhận restart mô phỏng"
                seen, hz = None, None
                lifecycle = "Inactive" if lifecycle else None
            elif self._fault and node_id == "lidar":
                state, error = "Mất dữ liệu", "Nguồn lỗi mô phỏng · mất /scan"
                seen, hz = None, 0.0
            elif self._fault and node_id == "slam":
                state, error = "Bị ảnh hưởng", "Mất dữ liệu LiDAR đầu vào"
                seen, hz = None, 0.0
            elif node_id == "slam" and self._floor is _UNKNOWN:
                seen, hz = None, None
            nodes.append({
                "id": node_id, "label": label, "name": name, "package": package,
                "state": state, "lifecycle": lifecycle, "topic": topic,
                "last_seen": seen, "hz": hz, "error": error, "recovery": recovery,
                "scope": self._scope_label(scope, label), "restartable": scope not in _LOCAL_ONLY,
            })
        return nodes

    def _telemetry(self) -> dict:
        x, y, yaw = self._pose
        wheel_l = self._v - 0.23 * self._w
        wheel_r = self._v + 0.23 * self._w
        position = f"X {x:.2f} m · Y {y:.2f} m"
        values = {
            "Vận tốc tuyến tính v (m/s)": round(self._v, 2),
            "Vận tốc góc w (rad/s)": round(self._w, 2),
            "Bánh trái đặt (m/s)": round(wheel_l, 2),
            "Bánh trái thực tế (m/s)": round(wheel_l * 0.98, 2),
            "Bánh phải đặt (m/s)": round(wheel_r, 2),
            "Bánh phải thực tế (m/s)": round(wheel_r * 0.98, 2),
            "Encoder trái (xung)": self._pulse_count,
            "Encoder phải (xung)": self._pulse_count,
            "IMU gyro Z (rad/s)": round(self._w, 2),
            "Góc hướng IEKF (°)": round(yaw * 180 / pi, 1),
            "Wheel Odometry": position,
            "IEKF Odometry": position,
            "Tần số LiDAR (Hz)": 0.0 if self._fault or "lidar" in self._restart_pending else 8.0,
            "Tần số camera (Hz)": None if "vision" in self._restart_pending else 12.0,
            "Trạng thái ESP32": "Phản hồi mô phỏng",
            "NAV ON/OFF": "ON" if self.readiness == "RUNNING" and len(self._path) > 1 else "OFF",
            "Cơ cấu nâng hạ": self._lift,
            "Công tắc trên": "Tác động" if self._lift == _LIFT_UP else "Nhả",
            "Công tắc dưới": "Tác động" if self._lift == _LIFT_DOWN else "Nhả",
            "Mang hàng": self._cargo or "Không mang hàng",
        }
        if self._reset_pending:
            values = dict.fromkeys(values)
            values.update({"Trạng thái ESP32": "Đang khởi tạo", "NAV ON/OFF": "OFF"})
        return values

    def snapshot(self) -> dict:
        obstacles = [(slot["x"], slot["y"]) for slot in self._warehouse if slot["physical"] == "OBSTACLE"]
        return {
            "connected": self.connected,
            "ros_connected": self._reset_pending is None,
            "mode": self.mode,
            "readiness": self.readiness,
            "reason": self.reason,
            "start": {
                "blocked_reason": self._why_start_blocked(),
                "resumes_mission": self._paused,
            },
            "lidar_fault": self._fault,
            "mission": self._mission(),
            "lift": self._lift,
            "cargo": self._cargo,
            "pallets": deepcopy(self._pallets),
            "warehouse": deepcopy(self._warehouse),
            "nodes": self._nodes(),
            "telemetry": self._telemetry(),
            "logs": deepcopy(list(self._logs)),
            "map": {
                "width": _WIDTH, "height": _HEIGHT, "resolution": _RESOLUTION,
                "origin": _ORIGIN, "cells": list(self._floor), "revision": self._revision,
            },
            "pose": self._pose,
            "home": self._home,
            "goal": self._goal,
            "path": list(self._path),
            "trajectory": list(self._trajectory),
            "obstacles": obstacles,
            "scan": (list(_SCAN) if self._floor is not _UNKNOWN and not self._fault
                     and "lidar" not in self._restart_pending else []),
            "scenario": self.scenario,
        }

