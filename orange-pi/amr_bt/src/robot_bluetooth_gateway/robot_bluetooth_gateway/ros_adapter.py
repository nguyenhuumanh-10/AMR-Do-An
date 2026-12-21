"""Read-only ROS 2 snapshot adapter for the warehouse AMR."""

import json
from array import array
from collections import deque
from datetime import datetime, timezone
from math import atan2, cos, hypot, isfinite, sin
from threading import Lock
from time import monotonic
from typing import NamedTuple

from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


_MAX_MAP_CELLS = 4_194_304
_MAX_GRAPH_NODES = 48
_MAX_SCAN_RANGES = 8192
_MAX_SCAN_POINTS = 256
_VALID_MAP_BYTES = bytes(range(101)) + bytes([255])
_WAREHOUSE_TOPIC = "/robot_task/virtual_warehouse_markers"
_FRESH_FOR = {"task": 2.5, "base": 2.5, "vision": 3.0, "map": 20.0, "plan": 3.0, "pose": 1.5,
              "warehouse": 4.0, "scan": 1.5, "scan_projection": 1.5}
_SLOT_IDS = ("A11", "A21", "B11", "B21")
_GOODS_NAMES = {"hang_a": "A", "hang_b": "B"}
_PALLET_STATES = {
    "PENDING": "Chờ lấy",
    "ACTIVE": "Đang xử lý",
    "PICKED": "Đã lấy",
    "DELIVERED": "Đã cất",
}
_SURVEY_STATES = {
    "SPIN_SURVEY_RIGHT", "AFTER_SURVEY_RIGHT_POSITION", "SPIN_SURVEY_LEFT",
    "AFTER_SURVEY_LEFT_FULL", "SURVEY_STAGE_NEXT", "SEARCH_LEFT_BOUNDARY_OBSERVE",
    "AFTER_SEARCH_FINAL_RETURN", "AFTER_SURVEY_RETURN", "SURVEY_REVIEW",
}
_NAV_STATES = {
    "NAV_EXPLORE_SLOT", "NAV_TO_PICK_STANDOFF", "NAV_SLOT",
    "RETURN_OBSERVATION", "RETURN_HOME",
}
_STATE_LABELS = {
    "IDLE": "Chờ Task Manager",
    "COMPLETE": "Hoàn thành",
    "FAULT": "Task Manager báo lỗi",
    "PAUSING": "Đang xác nhận dừng",
    "PAUSED": "Tạm dừng",
    "WAIT_NAV_SEARCH": "Chuẩn bị khảo sát",
    "WAIT_EXPLORE_IEKF_ODOM": "Chờ IEKF Odometry",
    "NAV_EXPLORE_SLOT": "Khảo sát kho",
    "WAIT_EXPLORE_MAP_SLOT": "Chờ bản đồ kho",
    "SPIN_EXPLORE_SCAN": "Quan sát kho",
    "WAIT_TARGET": "Chọn mục tiêu",
    "SECOND_LOCK_BACKOFF": "Lùi để xác minh pallet",
    "SECOND_LOCK_REALIGN": "Căn chỉnh lại pallet",
    "NAV_TO_PICK_STANDOFF": "Đến điểm tiếp cận pallet",
    "PICK_LIDAR_ACQUIRE": "Kiểm tra pallet bằng LiDAR",
    "PICK_LIDAR_ALIGN": "Căn chỉnh pallet",
    "PICK_LIDAR_DIRECT_STAGE": "Tiếp cận pallet",
    "PICK_LIDAR_DOCK_INSIDE": "Docking pallet",
    "PICK_NAV2_INSERT": "Tiến vào vị trí lấy",
    "WAIT_LIFT_UP_ARM": "Chuẩn bị nâng",
    "LIFT_UP_ARMING": "Chuẩn bị nâng",
    "LIFT_UP_ACTIVE": "Đang nâng",
    "WAIT_CARRY_ACK": "Chờ xác nhận mang hàng",
    "WAIT_PICK_CONFIRM": "Chờ xác nhận lấy",
    "WAIT_PICK_REAR_AND_NAV": "Chuẩn bị rời vị trí lấy",
    "BACK_OUT_PICK": "Lùi ra khỏi vị trí lấy",
    "AFTER_PICK_RETRACE": "Rời vị trí lấy",
    "SPIN_PICK_LEFT": "Quay sau khi lấy hàng",
    "AFTER_PICK_LEFT": "Kiểm tra sau khi quay",
    "NAV_SLOT": "Đưa pallet đến ô kho",
    "DOCK_SLOT": "Căn chỉnh ô kho",
    "WAIT_LIFT_DOWN_ARM": "Chuẩn bị hạ",
    "LIFT_DOWN_ARMING": "Chuẩn bị hạ",
    "LIFT_DOWN_ACTIVE": "Đang hạ",
    "WAIT_SETDOWN_ACK": "Chờ phản hồi hạ",
    "WAIT_DROP_CONFIRM": "Chờ xác nhận đặt",
    "WAIT_REAR_AND_NAV": "Chuẩn bị rời ô kho",
    "BACK_OUT": "Lùi ra khỏi ô kho",
    "AFTER_DROP_RETRACE": "Rời ô kho",
    "RETURN_OBSERVATION": "Trở lại vị trí quan sát",
    "RETURN_HOME": "Trở về HOME",
    "AFTER_RETURN_HOME": "Kiểm tra tại HOME",
    "WAIT_HOME_NAV_OFF": "Chờ xác nhận NAV OFF",
    "SPIN_RETURN": "Quay để trở về",
    "AFTER_TURN": "Kiểm tra hướng",
    "SPIN_HOME_SWEEP_RIGHT": "Quan sát bên phải tại HOME",
    "SPIN_HOME_SWEEP_LEFT": "Quan sát bên trái tại HOME",
    "SPIN_HOME_SWEEP_CENTER": "Căn giữa hướng tại HOME",
    "VERIFY_NAV2_SPIN": "Xác minh quay bằng Nav2",
}
_NODES = (
    ("robot_task_manager", "Robot Task Manager", "robot_task_manager", "/robot_task/status", "task"),
    ("robot_esp32_nav2_bridge", "ESP32 Bridge", "robot_esp32_nav2_bridge", "/robot_base/status", "base"),
    ("ldlidar_publisher_ld14", "LiDAR LD14", "ldlidar_ros2", "/scan", "scan"),
    ("robot_state_publisher", "Robot State Publisher", "robot_state_publisher", "/tf_static", None),
    ("robot_iekf_odom", "IEKF Odometry", "robot_iekf", "/iekf/odom", "iekf"),
    ("slam_toolbox", "SLAM Toolbox", "slam_toolbox", "/map", "map"),
    ("robot_vision", "Robot Vision", "robot_vision", "/vision/status", "vision"),
    ("planner_server", "Nav2 Planner", "nav2_planner", None, None),
    ("controller_server", "Nav2 Controller", "nav2_controller", None, None),
    ("bt_navigator", "BT Navigator", "nav2_bt_navigator", None, None),
    ("behavior_server", "Nav2 Behavior", "nav2_behaviors", None, None),
    ("docking_server", "OpenNav Docking", "opennav_docking", None, None),
)


class _Observation(NamedTuple):
    value: object
    received: float
    stamp: str


def _timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _text(value, limit=160):
    return value[:limit] if isinstance(value, str) and value else None


def _number(value):
    return value if type(value) in (int, float) and abs(value) <= 1e9 and isfinite(value) else None


def _count(value):
    return value if type(value) is int and 0 <= value <= 1_000_000 else None


def _flag(value):
    return value if type(value) is bool else None


def _kv_flag(value):
    return True if value == "1" else False if value == "0" else None


def _point(values, length):
    if not isinstance(values, (tuple, list)) or len(values) < length:
        return None
    point = [_number(value) for value in values[:length]]
    return point if all(value is not None for value in point) else None


def _unit_quaternion(quaternion):
    x, y, z, w = (_number(getattr(quaternion, k)) for k in ("x", "y", "z", "w"))
    if None in (x, y, z, w):
        return None
    norm = hypot(x, y, z, w)
    if norm < 1e-9:
        return None
    return tuple(component / norm for component in (x, y, z, w))


def _yaw(quaternion):
    rotation = _unit_quaternion(quaternion)
    if rotation is None:
        return None
    x, y, z, w = rotation
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _scan_points(scan, transform):
    """Project a bounded subset of valid scan returns into the target frame."""
    translation = transform.translation
    xy = _point((translation.x, translation.y), 2)
    rotation = _unit_quaternion(transform.rotation)
    if xy is None or rotation is None:
        return None
    angle_min, angle_increment, range_min, range_max = (
        _number(getattr(scan, key))
        for key in ("angle_min", "angle_increment", "range_min", "range_max")
    )
    if (None in (angle_min, angle_increment, range_min, range_max) or angle_increment == 0
            or not 0 <= range_min < range_max):
        return ()
    qx, qy, qz, qw = rotation
    rxx = 1.0 - 2.0 * (qy * qy + qz * qz)
    rxy = 2.0 * (qx * qy - qz * qw)
    ryx = 2.0 * (qx * qy + qz * qw)
    ryy = 1.0 - 2.0 * (qx * qx + qz * qz)
    step = max(1, (len(scan.ranges) + _MAX_SCAN_POINTS - 1) // _MAX_SCAN_POINTS)
    points = []
    for index in range(0, len(scan.ranges), step):
        distance = _number(scan.ranges[index])
        if distance is None or not range_min <= distance <= range_max or distance <= 0:
            continue
        angle = angle_min + index * angle_increment
        local_x, local_y = distance * cos(angle), distance * sin(angle)
        points.append((round(xy[0] + rxx * local_x + rxy * local_y, 4),
                       round(xy[1] + ryx * local_x + ryy * local_y, 4)))
    return tuple(points)


def _json_status(data):
    if len(data) > 65_536:
        return None
    try:
        parsed = json.loads(data)
    except (ValueError, RecursionError):
        return None
    return parsed if isinstance(parsed, dict) else None


def _kv_status(data):
    if len(data) > 8_192:
        return {}
    return dict(token.split("=", 1) for token in data.split() if "=" in token)


def _age_acceptable(now, key, sample):
    return sample is not None and now - sample.received <= _FRESH_FOR.get(key, 2.0)


def _recent_value(observations, key, now):
    sample = observations.get(key)
    return sample.value if _age_acceptable(now, key, sample) else None


def _readiness(task):
    state = _text(task.get("state"))
    if state == "FAULT":
        return "FAULT"
    if state == "COMPLETE":
        return "COMPLETE"
    if state in ("PAUSING", "PAUSED"):
        return state
    if state == "IDLE":
        if task.get("startup_ready") is True:
            return "READY"
        if task.get("bridge_connected") is False or task.get("startup_lift_phase") == "WAIT_LINK":
            return "WAITING_DEVICE"
        if task.get("startup_start_received") is True:
            return "INITIALIZING"
        return None
    if state in _STATE_LABELS or state in _SURVEY_STATES:
        return "RUNNING"
    return None


def _pallets(task, total):
    """Use the Task Manager's frozen, zero-based source IDs and original order."""
    inventory = task.get("survey_pick_order")
    if total is None or not isinstance(inventory, list) or len(inventory) > 96:
        return [], None
    pallets = []
    ids = set()
    active = []
    destination = task.get("slot")
    destination = destination if destination in _SLOT_IDS else None
    for source in inventory:
        if not isinstance(source, dict):
            return [], None
        index = _count(source.get("source_id"))
        if index is None or index in ids:
            return [], None
        ids.add(index)
        raw_status = _text(source.get("status"))
        selected = raw_status in ("ACTIVE", "PICKED")
        pallet = {
            "id": f"P{index + 1}",
            "kind": _GOODS_NAMES.get(_text(source.get("goods"))),
            "x": None,
            "y": None,
            "state": _PALLET_STATES.get(raw_status) or raw_status,
            "selected": selected,
            "locked": index == _count(task.get("pick_dock_locked_source_id")) if selected else False,
            "destination": destination if selected else None,
            "elapsed": None,
            "result": "Task Manager đã xác nhận" if raw_status == "DELIVERED" else None,
        }
        pallets.append(pallet)
        if selected:
            active.append(pallet["id"])
    return pallets, active[0] if len(active) == 1 else None


def _mission(task, pallets, active):
    state = _text(task.get("state"))
    total = _count(task.get("required_deliveries"))
    done = _count(task.get("delivered_count")) if total is not None else None
    if total is not None and done is not None and done > total:
        done = None
    inventory_known = total is not None and len(pallets) == total and all(row["kind"] for row in pallets)
    destination = task.get("slot") if task.get("slot") in _SLOT_IDS else None
    return {
        "name": "Robot Task Manager" if state else None,
        "stage": "Khảo sát pallet" if state in _SURVEY_STATES else _STATE_LABELS.get(state, state),
        "state": state,
        "pallet_id": active,
        "kind": _GOODS_NAMES.get(_text(task.get("goods"))),
        "destination": destination,
        "surveying": total is None and state in _SURVEY_STATES,
        "survey_detected": None,
        "total": total,
        "completed": done,
        "remaining": total - done if done is not None else None,
        "count_a": sum(row["kind"] == "A" for row in pallets) if inventory_known else None,
        "count_b": sum(row["kind"] == "B" for row in pallets) if inventory_known else None,
        "elapsed": None,
    }


def _positive_dimensions(values):
    size = _point(values, 2)
    return size if size is not None and all(0.0 < dimension <= 20.0 for dimension in size) else None


def _warehouse_geometry(markers):
    """Decode the configured, full warehouse MarkerArray from Task Manager."""
    slots, zones, verified_zones = {}, {}, set()
    if len(markers) > 32:
        return None
    for marker in markers:
        if marker.action == Marker.DELETEALL:
            slots.clear()
            zones.clear()
            verified_zones.clear()
            continue
        if marker.action != Marker.ADD or marker.header.frame_id != "map":
            continue
        if marker.ns == "warehouse_label" and marker.type == Marker.TEXT_VIEW_FACING:
            if marker.id in (120, 121):
                zone_id = "AB"[marker.id - 120]
                if marker.text == f"KHO {zone_id} - READY":
                    verified_zones.add(zone_id)
            continue
        if marker.type != Marker.CUBE:
            continue
        if marker.ns == "pallet_slot" and 200 <= marker.id < 204:
            target, identifier = slots, _SLOT_IDS[marker.id - 200]
        elif marker.ns == "warehouse_zone" and marker.id in (100, 101):
            target, identifier = zones, "AB"[marker.id - 100]
        else:
            continue
        position = marker.pose.position
        xy = _point((position.x, position.y), 2)
        yaw = _yaw(marker.pose.orientation)
        dimensions = _positive_dimensions((marker.scale.x, marker.scale.y))
        if xy is not None and yaw is not None and dimensions is not None:
            target[identifier] = {
                "id": identifier, "x": xy[0], "y": xy[1], "yaw": yaw,
                "depth_m": dimensions[0], "width_m": dimensions[1],
            }
    if len(slots) != 4 or len(zones) != 2:
        return None
    return {"slots": slots, "zones": list(zones.values()), "verified": verified_zones == {"A", "B"}}


def _warehouse(task, active, geometry, updated_at=None):
    if not task and geometry is None:
        return []
    poses = task.get("virtual_slots_map")
    if not poses:
        poses = task.get("warehouse_proposed_slots_map")
    occupancy = task.get("occupied")
    poses = poses if isinstance(poses, dict) else {}
    occupancy = occupancy if isinstance(occupancy, dict) else {}
    dimensions = _positive_dimensions(task.get("pallet_size_m"))
    stock_confirmed = task.get("stock_physically_confirmed") is True
    result = []
    for slot in _SLOT_IDS:
        position = _point(poses.get(slot), 3)
        actual = geometry["slots"].get(slot, {}) if geometry else {}
        selected = task.get("slot") == slot
        occupied = occupancy.get(slot)
        physical = "UNKNOWN"
        if occupied is True:
            physical = "OCCUPIED"
        elif occupied is False and stock_confirmed:
            physical = "EMPTY"
        result.append({
            "id": slot,
            "kind": slot[0],
            "x": actual.get("x", position[0] if position else None),
            "y": actual.get("y", position[1] if position else None),
            "yaw": actual.get("yaw", position[2] if position else None),
            "width_m": actual.get("width_m", dimensions[0] if dimensions else None),
            "depth_m": actual.get("depth_m", dimensions[1] if dimensions else None),
            "survey_confirmed": (
                task.get("warehouse_layout_verified") is not False
                and ((task.get("warehouse_layout_verified") is True and position is not None)
                     or bool(geometry and geometry["verified"] and actual))
            ),
            "physical": physical,
            "selected": selected,
            "cargo": None,
            "incoming": active if selected and occupied is not True else None,
            "obstacle": None,
            "updated_at": updated_at if type(occupied) is bool else None,
        })
    return result


def _warehouse_layout(task, geometry):
    if not task and geometry is None:
        return None
    return {
        "zones": geometry["zones"] if geometry else [],
        "verified": (bool(geometry and geometry["verified"])
                     and task.get("warehouse_layout_verified") is not False),
        "frame": "map",
        "source": _WAREHOUSE_TOPIC if geometry else "/robot_task/status",
        "pallet_size_m": _positive_dimensions(task.get("pallet_size_m")),
        "gap_m": _number(task.get("warehouse_x_gap_m")),
    }


class RosMonitor(Node):
    """Observe existing publishers and expose immutable snapshot values to RFCOMM."""

    def __init__(self):
        super().__init__("robot_bluetooth_gateway", enable_rosout=False, start_parameter_services=False)
        self._lock = Lock()
        self._observations = {}
        self._arrival_times = {}
        self._events = deque(maxlen=16)
        self._scan_samples = deque(maxlen=20)
        self._graph = set()
        self._map_revision = 0
        self._session_cutover_ns = 0
        self._control_task_session = None
        self._resetting = False
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        self.create_subscription(String, "/robot_task/status", self._on_task, 10)
        self.create_subscription(String, "/robot_task/events", self._on_event, 10)
        self.create_subscription(String, "/robot_base/status", self._on_base, 10)
        self.create_subscription(String, "/vision/status", self._on_vision, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        ))
        self.create_subscription(MarkerArray, _WAREHOUSE_TOPIC, self._on_warehouse, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        ))
        self.create_subscription(Path, "/plan", self._on_plan, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/iekf/odom", self._on_iekf, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data_raw", self._on_imu, qos_profile_sensor_data)
        self.create_timer(0.5, self._poll_graph_and_tf)

    def _record_unlocked(self, key, value, source_age=0.0):
        received = monotonic()
        self._observations[key] = _Observation(value, received - max(0.0, source_age), _timestamp())
        self._arrival_times.setdefault(key, deque(maxlen=64)).append(received)

    def _record(self, key, value, source_age=0.0):
        with self._lock:
            self._record_unlocked(key, value, source_age)

    def _on_task(self, msg):
        value = _json_status(msg.data)
        if value is not None and _text(value.get("state")):
            self._record("task", value)

    def _on_base(self, msg):
        value = _kv_status(msg.data)
        if _kv_flag(value.get("connected")) is not None:
            self._record("base", value)

    def _on_vision(self, msg):
        value = _json_status(msg.data)
        if value is not None and _text(value.get("state")):
            self._record("vision", value)

    def _on_warehouse(self, msg):
        geometry = _warehouse_geometry(msg.markers)
        with self._lock:
            if geometry is None:
                if len(msg.markers) == 1 and msg.markers[0].action == Marker.DELETEALL:
                    stamp = msg.markers[0].header.stamp
                    if stamp.sec * 1_000_000_000 + stamp.nanosec >= self._session_cutover_ns:
                        self._observations.pop("warehouse", None)
                return
            stamps = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                      for m in msg.markers if m.action == Marker.ADD]
            if not stamps or max(stamps) < self._session_cutover_ns:
                return
            self._record_unlocked("warehouse", geometry)

    def _on_event(self, msg):
        message = _text(msg.data, 240)
        if message:
            with self._lock:
                self._events.append({
                    "time": _timestamp(),
                    "level": "INFO",
                    "node": "robot_task_manager",
                    "code": None,
                    "message": message,
                    "mission": None,
                    "pallet": None,
                    "destination": None,
                    "recovery": None,
                })

    def _on_map(self, msg):
        info = msg.info
        width, height = info.width, info.height
        if (msg.header.frame_id != "map" or width < 1 or height < 1
                or width * height > _MAX_MAP_CELLS or len(msg.data) != width * height):
            return
        position = info.origin.position
        origin = _point((position.x, position.y), 2)
        yaw = _yaw(info.origin.orientation)
        resolution = _number(info.resolution)
        if origin is None or yaw is None or resolution is None or resolution <= 0:
            return
        packed = msg.data.tobytes() if isinstance(msg.data, array) else array("b", msg.data).tobytes()
        if len(packed) != width * height or packed.translate(None, _VALID_MAP_BYTES):
            return
        value = {
            "width": width,
            "height": height,
            "resolution": resolution,
            "origin": tuple(origin),
            "origin_yaw": yaw,
            "frame": "map",
            "cells": packed,
        }
        with self._lock:
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if stamp and stamp < self._session_cutover_ns:
                return
            previous = self._observations.get("map")
            if previous is None or any(previous.value[key] != item for key, item in value.items()):
                self._map_revision += 1
            self._record_unlocked("map", {**value, "revision": self._map_revision})

    def _stamp_age(self, stamp, age_limit):
        sent = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.get_clock().now().nanoseconds - sent) / 1e9
        return age if sent > 0 and -0.5 <= age <= age_limit else None

    def _on_plan(self, msg):
        source_age = self._stamp_age(msg.header.stamp, _FRESH_FOR["plan"])
        if msg.header.frame_id != "map" or source_age is None:
            return
        count = len(msg.poses)
        if count == 0:
            self._record("plan", (), source_age)
            return
        step = max(1, (count + 119) // 120)
        indices = list(range(0, count - 1, step)) + [count - 1]
        points = []
        for index in indices:
            pose = msg.poses[index]
            if pose.header.frame_id not in ("", "map"):
                return
            position = pose.pose.position
            xy = _point((position.x, position.y), 2)
            if xy is None:
                return
            points.append(tuple(xy))
        self._record("plan", tuple(points), source_age)

    def _on_scan(self, msg):
        if len(msg.ranges) <= _MAX_SCAN_RANGES:
            with self._lock:
                stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                if stamp < self._session_cutover_ns:
                    return
                self._scan_samples.append(msg)
                self._record_unlocked("scan", True)

    def _refresh_scan_projection(self):
        with self._lock:
            scans = tuple(self._scan_samples)
            cutover = self._session_cutover_ns
        if not scans:
            return
        state = "STALE"
        points = ()
        age = 0.0
        # TF messages for the newest scan may still be in flight. Search back
        # only among recent scans and look up the transform at its exact stamp.
        for scan in reversed(scans):
            header = scan.header
            source_age = self._stamp_age(header.stamp, _FRESH_FOR["scan_projection"])
            if source_age is None:
                continue
            state = "NO_TF"
            frame = _text(header.frame_id, 100)
            if frame is None:
                continue
            try:
                stamped = self._tf_buffer.lookup_transform("map", frame, Time.from_msg(header.stamp))
            except TransformException:
                continue
            projected = _scan_points(scan, stamped.transform)
            if projected is None:
                continue
            state = "OK" if projected else "NO_POINTS"
            points = projected
            age = source_age
            break
        with self._lock:
            if cutover == self._session_cutover_ns:
                self._record_unlocked("scan_projection", (state, points), age)

    def _on_imu(self, msg):
        value = _number(msg.angular_velocity.z)
        if value is not None and msg.angular_velocity_covariance[0] != -1.0:
            self._record("imu", value)

    def _on_wheel(self, msg):
        self._on_odom("wheel", msg)

    def _on_iekf(self, msg):
        self._on_odom("iekf", msg)

    def _on_odom(self, key, msg):
        position = msg.pose.pose.position
        xy = _point((position.x, position.y), 2)
        twist = msg.twist.twist
        if xy is not None:
            self._record(key, {
                "frame": _text(msg.header.frame_id, 64),
                "xy": xy,
                "v": _number(twist.linear.x),
                "w": _number(twist.angular.z),
            })

    def _poll_graph_and_tf(self):
        graph = {
            f"{namespace.rstrip('/')}/{name}"
            for name, namespace in self.get_node_names_and_namespaces()
        }
        with self._lock:
            self._graph = graph
        self._refresh_scan_projection()
        try:
            stamped = self._tf_buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return
        source_age = self._stamp_age(stamped.header.stamp, _FRESH_FOR["pose"])
        if source_age is None:
            return
        transform = stamped.transform
        xy = _point((transform.translation.x, transform.translation.y), 2)
        yaw = _yaw(transform.rotation)
        if xy is not None and yaw is not None:
            with self._lock:
                stamp = stamped.header.stamp.sec * 1_000_000_000 + stamped.header.stamp.nanosec
                if stamp >= self._session_cutover_ns:
                    self._record_unlocked("pose", (*xy, yaw), source_age)

    def latest_map(self):
        """Return a fresh map descriptor, sharing only immutable occupancy bytes."""
        with self._lock:
            current = _recent_value(self._observations, "map", monotonic())
            if current is None:
                return None
            return {**current, "origin": list(current["origin"])}

    def set_control_session(self, task_session_id, resetting):
        with self._lock:
            changed = (task_session_id is not None and self._control_task_session is not None
                       and task_session_id != self._control_task_session)
            began_reset = resetting and not self._resetting
            self._resetting = resetting
            if task_session_id is not None:
                self._control_task_session = task_session_id
            if not changed and not began_reset:
                return
            self._session_cutover_ns = self.get_clock().now().nanoseconds
            for key in ("task", "warehouse", "map", "plan", "pose", "scan", "scan_projection"):
                self._observations.pop(key, None)
            self._scan_samples.clear()
            self._events.clear()
        # Keep the URDF static transforms. Existing transient-local
        # subscriptions do not replay them merely because a TF buffer cleared.

    def snapshot(self):
        now = monotonic()
        with self._lock:
            observations = dict(self._observations)
            graph = self._graph.copy()
            events = list(self._events)
            rates = {}
            for key, stamps in self._arrival_times.items():
                recent = [stamp for stamp in stamps if now - stamp <= 5.0]
                if len(recent) >= 2 and recent[-1] > recent[0]:
                    rates[key] = round((len(recent) - 1) / (recent[-1] - recent[0]), 2)

        task = _recent_value(observations, "task", now) or {}
        base = _recent_value(observations, "base", now) or {}
        vision = _recent_value(observations, "vision", now) or {}
        # An occupied slot stays occupied during a short Task Manager silence.
        # Only warehouse display uses these observations past their freshness limit.
        task_sample = observations.get("task")
        warehouse_sample = observations.get("warehouse")
        warehouse_task = task if task or task_sample is None else {**task_sample.value, "slot": None}
        geometry = warehouse_sample.value if warehouse_sample else None
        warehouse_stale = (
            task_sample is not None and not _age_acceptable(now, "task", task_sample)
            or warehouse_sample is not None and not _age_acceptable(now, "warehouse", warehouse_sample)
        )
        source_map = _recent_value(observations, "map", now)
        total = _count(task.get("required_deliveries"))
        pallets, active = _pallets(task, total)
        mission = _mission(task, pallets, active)
        carrying = _flag(task.get("carrying"))
        if carrying is None:
            base_cargo = _text(base.get("cargo"))
            carrying = {"CARRY": True, "EMPTY": False}.get(base_cargo)
        cargo = (active or ("Hàng " + mission["kind"] if mission["kind"] else "pallet")) if carrying else None
        lift = _text(base.get("lift_pos"))
        if lift == "UNKNOWN":
            lift = None
        reason = (_text(task.get("reason"), 240) or _text(task.get("startup_mission_wait_reason"), 240)
                  or "Đang chờ dữ liệu /robot_task/status")
        pose = _recent_value(observations, "pose", now)
        scan_state, scan_points = "MISSING", ()
        if "scan" in observations:
            if not _recent_value(observations, "scan", now):
                scan_state = "STALE"
            else:
                scan_state, scan_points = _recent_value(
                    observations, "scan_projection", now,
                ) or ("NO_TF", ())
        path = _recent_value(observations, "plan", now) if (
            mission["state"] in _NAV_STATES and task.get("nav_enabled") is True
        ) else None
        return {
            "ros_connected": any(_recent_value(observations, key, now) is not None
                                 for key in ("task", "base", "scan", "iekf", "vision")),
            "mode": None,
            "readiness": _readiness(task),
            "reason": reason,
            "start": {"blocked_reason": "Kết nối chỉ đọc", "resumes_mission": False},
            "mission": mission,
            "pallets": pallets,
            "warehouse": _warehouse(warehouse_task, active, geometry, task_sample.stamp if task_sample else None),
            "warehouse_layout": _warehouse_layout(warehouse_task, geometry),
            "warehouse_stale": warehouse_stale,
            "cargo": cargo,
            "carrying": carrying,
            "lift": lift,
            "nodes": self._node_details(observations, graph, rates, now, task, base, vision),
            "telemetry": self._telemetry(observations, rates, now, task, base, vision, lift, carrying),
            "logs": events,
            "map_revision": source_map["revision"] if source_map else None,
            "pose": list(pose) if pose else None,
            "home": _point(task.get("session_home_map"), 2),
            "goal": list(path[-1]) if path else None,
            "path": [list(xy) for xy in path] if path else [],
            "trajectory": [],
            "obstacles": [],
            "scan": [list(point) for point in scan_points],
            "scan_state": scan_state,
            "scan_frame": "map" if scan_state in ("OK", "NO_POINTS") else None,
        }

    @staticmethod
    def _node_details(observations, graph, rates, now, task, base, vision):
        nodes = []
        for name, label, package, topic, key in _NODES:
            sample = observations.get(key)
            fresh = _age_acceptable(now, key, sample)
            node_name = "/" + name
            if fresh:
                state = "Có dữ liệu"
            elif sample is not None:
                state = "Dữ liệu cũ"
            elif node_name in graph:
                state = "Có trong ROS graph"
            else:
                state = "Chưa quan sát thấy"
            error = None
            if key == "task" and task.get("state") == "FAULT":
                error = _text(task.get("reason")) or "Task Manager báo lỗi"
            elif key == "base":
                raw_error = _text(base.get("error"))
                error = raw_error if raw_error not in (None, "NONE", "OK") else None
            elif key == "vision" and vision.get("state") in ("CAMERA_STALE", "WAITING_FOR_NPU"):
                error = vision["state"]
            nodes.append({
                "id": name,
                "label": label,
                "name": node_name,
                "package": package,
                "topic": topic,
                "state": state,
                "lifecycle": None,
                "last_seen": sample.stamp if sample is not None else None,
                "hz": rates.get(key) if fresh else None,
                "error": error,
                "recovery": None,
                "scope": "Chỉ đọc",
                "restartable": False,
            })
        known = {row["name"] for row in nodes}
        discovered = sorted(name for name in graph - known if len(name) <= 120)
        for name in discovered[:max(0, _MAX_GRAPH_NODES - len(nodes))]:
            nodes.append({
                "id": name,
                "name": name,
                "label": name.rsplit("/", 1)[-1],
                "state": "Có trong ROS graph",
                "scope": "Chỉ đọc",
                "restartable": False,
            })
        return nodes

    @staticmethod
    def _telemetry(observations, rates, now, task, base, vision, lift, carrying):
        values = {}
        connected = _kv_flag(base.get("connected"))
        if connected is not None:
            values["ESP32 kết nối (Bridge)"] = "Có" if connected else "Không"
        nav = _kv_flag(base.get("nav"))
        if nav is None:
            nav = _flag(task.get("nav_enabled"))
        if nav is not None:
            values["NAV ON/OFF"] = "ON" if nav else "OFF"
        if carrying is not None:
            values["Đang mang pallet"] = "Có" if carrying else "Không"
        if lift is not None:
            values["Công tắc/vị trí cơ cấu nâng"] = lift
        imu = _recent_value(observations, "imu", now)
        if imu is not None:
            values["Vận tốc góc IMU Z (rad/s)"] = round(imu, 4)
        if _recent_value(observations, "scan", now) and rates.get("scan") is not None:
            values["Tốc độ nhận /scan (Hz)"] = rates["scan"]
        if vision:
            values["Trạng thái /vision/status"] = _text(vision.get("state"))
        for key, name in (("wheel", "Wheel Odometry"), ("iekf", "IEKF Odometry")):
            odom = _recent_value(observations, key, now)
            if odom is not None:
                x, y = odom["xy"]
                values[f"{name} · tọa độ {odom['frame'] or 'không rõ frame'} (m)"] = f"X {x:.3f} · Y {y:.3f}"
                if odom["v"] is not None:
                    values[f"{name} · vận tốc (m/s)"] = round(odom["v"], 4)
                if odom["w"] is not None:
                    values[f"{name} · vận tốc góc (rad/s)"] = round(odom["w"], 4)
        return values

