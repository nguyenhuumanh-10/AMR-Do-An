"""Vietnamese Qt view for map-frame robot telemetry."""

import math
from collections.abc import Mapping

from PySide6.QtCore import QPointF, QRectF, QSize, QSizeF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import (
    QHBoxLayout,
    QLabel,
    QMenu,
    QPushButton,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)


BACKGROUND = "#0b111a"
TEAL = "#57e3d4"
BLUE = "#59aaff"
AMBER = "#ffcb72"
MUTED = "#95a9bd"
SLOT_COLORS = {
    "unknown": "#5b697b",
    "empty": "#a9b8c8",
    "occupied": "#6cda9e",
    "obstacle": "#ff7d87",
}
LAYERS = (
    ("grid", "Bản đồ chiếm chỗ", True),
    ("home", "Vị trí HOME", True),
    ("pose", "Vị trí và hướng robot", True),
    ("pallets", "Pallet nguồn và pallet đang khóa", True),
    ("warehouse", "Ô kho và ô đích", True),
    ("goal", "Đích trên đường đi", True),
    ("path", "Đường đi hiện tại", True),
    ("trajectory", "Quỹ đạo đã đi", True),
    ("obstacles", "Vật cản", True),
    ("scan", "Điểm LiDAR", False),
)


def _point(value):
    if not isinstance(value, (tuple, list)) or len(value) < 2:
        return None
    x, y = value[:2]
    if not all(isinstance(item, (int, float)) and math.isfinite(item) for item in (x, y)):
        return None
    return QPointF(x, y)


def _pen(color, width=1.0, style=Qt.PenStyle.SolidLine):
    pen = QPen(QColor(color), width, style)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    return pen


def _warehouse_geometry(item):
    center = _point((item.get("x"), item.get("y")))
    depth, width, yaw = (item.get(key) for key in ("depth_m", "width_m", "yaw"))
    if center is None or any(
        not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value)
        for value in (depth, width, yaw)
    ):
        return ()
    if depth <= 0 or width <= 0:
        return ()
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return tuple(
        center + QPointF(dx * cosine - dy * sine, dx * sine + dy * cosine)
        for dx, dy in (
            (-depth / 2, -width / 2), (depth / 2, -width / 2),
            (depth / 2, width / 2), (-depth / 2, width / 2),
        )
    )


def _map_frame(snapshot):
    return (snapshot.get("map") or {}).get("frame") or "map"


def _warehouse_frame_matches(snapshot):
    frame = (snapshot.get("warehouse_layout") or {}).get("frame") or "map"
    return frame == _map_frame(snapshot)


def _map_pose(snapshot):
    if (snapshot.get("pose_frame") or "map") == _map_frame(snapshot):
        return snapshot.get("pose")
    return None


def _map_scan(snapshot):
    if (snapshot.get("scan_frame") or "map") != _map_frame(snapshot):
        return ()
    if snapshot.get("scan_state") not in (None, "OK"):
        return ()
    return snapshot.get("scan") or ()


class _MapCanvas(QWidget):
    following_changed = Signal(bool)

    def __init__(self, compact, parent=None, *, live=False, warehouse_only=False):
        super().__init__(parent)
        self.setObjectName("SlamCanvas")
        self.setAccessibleName("Sơ đồ kho" if warehouse_only else "Bản đồ SLAM")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumHeight(165 if compact and live else 205 if compact else 315)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip("Cuộn để thu phóng. Kéo để di chuyển bản đồ.")
        self._compact = compact
        self._live = live
        self._warehouse_only = warehouse_only
        self._snapshot = {}
        self._grid_key = None
        self._grid_image = QImage()
        self._grid_extent = None
        self._grid_origin = None
        self._grid_size = QSizeF()
        self._grid_yaw = 0.0
        self._grid_has_observations = False
        self._layers = {key: enabled for key, _, enabled in LAYERS}
        if self._live:
            self._layers["scan"] = True
        self._zoom = 1.0
        self._center = None
        self._drag_start = None
        self._following = False
        self._label_rects = []

    def layer_visible(self, key):
        return self._layers[key]

    def sizeHint(self):
        if self._compact and self._live:
            return QSize(380, 165)
        return QSize(500, 260) if self._compact else QSize(780, 470)

    def set_snapshot(self, snapshot):
        self._snapshot = snapshot
        if not self._warehouse_only:
            self._update_grid(snapshot.get("map"))
        self.update()

    def set_layer(self, key, visible):
        self._layers[key] = visible
        self.update()

    def set_following(self, enabled):
        if self._following != enabled:
            self._following = enabled
            self.following_changed.emit(enabled)
            self.update()

    def fit_view(self):
        self._center = None
        self._zoom = 1.0
        self.set_following(False)
        self.update()

    def zoom(self, factor, anchor=None):
        if anchor is None:
            anchor = QPointF(self.width() / 2, self.height() / 2)
        center, scale = self._transform()
        world_anchor = self._to_world(anchor, center, scale)
        self._zoom = min(12.0, max(0.25, self._zoom * factor))
        if not self._following:
            _, new_scale = self._transform()
            self._center = QPointF(
                world_anchor.x() - (anchor.x() - self.width() / 2) / new_scale,
                world_anchor.y() + (anchor.y() - self.height() / 2) / new_scale,
            )
        self.update()

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        if delta:
            self.zoom(1.2 ** (delta / 120), event.position())
            event.accept()
        else:
            super().wheelEvent(event)

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self._drag_start = event.position()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._drag_start is None:
            super().mouseMoveEvent(event)
            return
        delta = event.position() - self._drag_start
        if not delta.isNull():
            center, scale = self._transform()
            self.set_following(False)
            self._center = QPointF(
                center.x() - delta.x() / scale,
                center.y() + delta.y() / scale,
            )
            self._drag_start = event.position()
            self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and self._drag_start is not None:
            self._drag_start = None
            self.setCursor(Qt.CursorShape.OpenHandCursor)
            event.accept()
        else:
            super().mouseReleaseEvent(event)

    def _update_grid(self, grid):
        if not isinstance(grid, Mapping):
            self._clear_grid()
            return
        width = grid.get("width")
        height = grid.get("height")
        resolution = grid.get("resolution")
        origin = _point(grid.get("origin"))
        yaw = grid.get("origin_yaw", 0.0)
        cells = grid.get("cells")
        if (
            not isinstance(width, int)
            or not isinstance(height, int)
            or width < 1
            or height < 1
            or not isinstance(resolution, (int, float))
            or not math.isfinite(resolution)
            or resolution <= 0
            or origin is None
            or not isinstance(yaw, (int, float))
            or not math.isfinite(yaw)
            or not isinstance(cells, (list, tuple))
            or len(cells) != width * height
        ):
            self._clear_grid()
            return

        revision = grid.get("revision")
        content_key = revision if revision is not None else id(cells)
        key = (content_key, width, height, resolution, origin.x(), origin.y(), yaw)
        if key == self._grid_key:
            return

        unknown = (20, 32, 46)
        free = (39, 57, 74)
        occupied = (158, 178, 197)
        palette = [bytes(unknown)]
        palette.extend(
            bytes(round(low + (high - low) * value / 100) for low, high in zip(free, occupied))
            for value in range(101)
        )
        pixels = b"".join(
            palette[value + 1] if isinstance(value, int) and -1 <= value <= 100 else palette[0]
            for value in cells
        )
        image = QImage(pixels, width, height, width * 3, QImage.Format.Format_RGB888)
        # Grid rows start at the world origin and increase towards +Y.
        self._grid_image = image.mirrored(False, True)
        self._grid_origin = origin
        self._grid_size = QSizeF(width * resolution, height * resolution)
        self._grid_yaw = yaw
        self._grid_extent = self._grid_bounds()
        self._grid_key = key
        self._grid_has_observations = any(isinstance(value, int) and 0 <= value <= 100 for value in cells)

    def _grid_bounds(self):
        origin = self._grid_origin
        width = self._grid_size.width()
        height = self._grid_size.height()
        cosine, sine = math.cos(self._grid_yaw), math.sin(self._grid_yaw)
        corners = (
            (origin.x() + x * cosine - y * sine, origin.y() + x * sine + y * cosine)
            for x, y in ((0, 0), (width, 0), (0, height), (width, height))
        )
        x_values, y_values = zip(*corners)
        return QRectF(QPointF(min(x_values), min(y_values)), QPointF(max(x_values), max(y_values)))

    def _clear_grid(self):
        self._grid_key = None
        self._grid_image = QImage()
        self._grid_extent = None
        self._grid_origin = None
        self._grid_has_observations = False

    def _transform(self):
        extent = self._warehouse_extent() if self._warehouse_only else self._grid_extent
        if extent is None and self._live:
            extent = self._foreground_extent()
        pose = _point(_map_pose(self._snapshot))
        if extent is None:
            center = pose or QPointF()
            extent = QRectF(center.x() - 5.0, center.y() - 3.5, 10.0, 7.0)
        margin = 20 if self._compact else 34
        has_slot_labels = self._warehouse_only or (
            self._live and self._snapshot.get("warehouse") and _warehouse_frame_matches(self._snapshot)
        )
        horizontal_margin = 50 if has_slot_labels else margin
        scale = min(
            max(1, self.width() - 2 * horizontal_margin) / extent.width(),
            max(1, self.height() - 2 * margin) / extent.height(),
        ) * self._zoom
        center = pose if self._following else self._center
        return center if center is not None else extent.center(), scale

    def _foreground_extent(self):
        snapshot = self._snapshot
        positions = [_map_pose(snapshot), snapshot.get("goal"), snapshot.get("home"), *_map_scan(snapshot)]
        if _warehouse_frame_matches(snapshot):
            for slot in snapshot.get("warehouse") or ():
                positions.append((slot.get("x"), slot.get("y")))
                positions.extend((p.x(), p.y()) for p in _warehouse_geometry(slot))
        points = [point for value in positions if (point := _point(value)) is not None]
        if not points:
            return None
        xs = [point.x() for point in points]
        ys = [point.y() for point in points]
        rectangle = QRectF(QPointF(min(xs), min(ys)), QPointF(max(xs), max(ys)))
        x_padding = max(0.15, (1.0 - rectangle.width()) / 2)
        y_padding = max(0.15, (1.0 - rectangle.height()) / 2)
        return rectangle.adjusted(-x_padding, -y_padding, x_padding, y_padding)

    def _warehouse_extent(self):
        zones = (self._snapshot.get("warehouse_layout") or {}).get("zones") or ()
        points = [
            point
            for item in (*zones, *(self._snapshot.get("warehouse") or ()))
            for point in _warehouse_geometry(item)
        ]
        if not points:
            return None
        xs = [point.x() for point in points]
        ys = [point.y() for point in points]
        return QRectF(QPointF(min(xs), min(ys)), QPointF(max(xs), max(ys))).adjusted(
            -0.08, -0.08, 0.08, 0.08,
        )

    def _to_world(self, screen, center, scale):
        return QPointF(
            center.x() + (screen.x() - self.width() / 2) / scale,
            center.y() - (screen.y() - self.height() / 2) / scale,
        )

    def _to_screen(self, point, center, scale):
        return QPointF(
            self.width() / 2 + (point.x() - center.x()) * scale,
            self.height() / 2 - (point.y() - center.y()) * scale,
        )

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor(BACKGROUND))
        self._label_rects.clear()
        center, scale = self._transform()

        def screen(point):
            return self._to_screen(point, center, scale)

        self._draw_coordinates(painter, center, scale, screen)
        if self._warehouse_only:
            if self._warehouse_extent() is not None:
                self._draw_warehouse(painter, screen)
                self._draw_scale(painter, scale)
            else:
                painter.setFont(QFont("Segoe UI", 10))
                painter.setPen(QColor(MUTED))
                painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "Chờ sơ đồ từ node kho trên Orange Pi")
            painter.end()
            return
        if self._layers["grid"] and self._grid_extent is not None:
            width = self._grid_size.width() * scale
            height = self._grid_size.height() * scale
            target = QRectF(0, -height, width, height)
            painter.save()
            painter.translate(screen(self._grid_origin))
            painter.rotate(-math.degrees(self._grid_yaw))
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, False)
            painter.drawImage(target, self._grid_image)
            painter.setPen(_pen("#46596c"))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawRect(target)
            painter.restore()

        if self._layers["scan"]:
            self._draw_points(painter, screen, _map_scan(self._snapshot), "#ffc96c", 1.4, 550)
        if self._layers["trajectory"]:
            self._draw_polyline(painter, screen, "trajectory", TEAL, 1.8, Qt.PenStyle.DotLine)
        if self._layers["path"]:
            self._draw_polyline(painter, screen, "path", BLUE, 2.3, Qt.PenStyle.DashLine)
        if self._layers["obstacles"]:
            self._draw_points(painter, screen, self._snapshot.get("obstacles") or (), "#ff7d87", 3.0, 400)

        warehouse_available = (
            _warehouse_frame_matches(self._snapshot) if self._live else self._grid_has_observations
        )
        if self._layers["warehouse"] and warehouse_available:
            self._draw_warehouse(painter, screen)
        if self._layers["pallets"]:
            self._draw_pallets(painter, screen)
        if self._layers["home"]:
            self._draw_home(painter, screen)
        if self._layers["goal"]:
            self._draw_goal(painter, screen)
        if self._layers["pose"]:
            self._draw_robot(painter, screen)

        readiness = self._snapshot.get("readiness")
        if readiness == "RESETTING":
            status = "Đang khởi tạo lại · bản đồ đã xóa"
        elif readiness == "STOPPED" and self._snapshot.get("start", {}).get("resumes_mission"):
            status = "Tạm dừng · giữ nguyên bản đồ và tuyến đường"
        elif self._grid_extent is None:
            status = "Chưa nhận được lưới bản đồ"
        elif not self._grid_has_observations:
            status = "Bản đồ chưa có vùng đã khảo sát"
        else:
            status = ""
        if status:
            painter.setFont(QFont("Segoe UI", 9))
            painter.setPen(QColor(MUTED))
            painter.drawText(QRectF(12, 10, self.width() - 24, 22), status)
        if not self._compact:
            self._draw_scale(painter, scale)
        painter.end()

    def _draw_coordinates(self, painter, center, scale, screen):
        painter.setPen(_pen("#15202e"))
        top_left = self._to_world(QPointF(0, 0), center, scale)
        bottom_right = self._to_world(QPointF(self.width(), self.height()), center, scale)
        spacing = max(1, math.ceil(20 / scale))
        for x in range(math.floor(top_left.x()), math.ceil(bottom_right.x()) + 1, spacing):
            line_x = screen(QPointF(x, 0)).x()
            painter.drawLine(QPointF(line_x, 0), QPointF(line_x, self.height()))
        for y in range(math.floor(bottom_right.y()), math.ceil(top_left.y()) + 1, spacing):
            line_y = screen(QPointF(0, y)).y()
            painter.drawLine(QPointF(0, line_y), QPointF(self.width(), line_y))

    def _draw_polyline(self, painter, screen, key, color, width, pen_style):
        path = QPainterPath()
        drawing = False
        for value in self._snapshot.get(key) or ():
            point = _point(value)
            if point is None:
                drawing = False
            elif drawing:
                path.lineTo(screen(point))
            else:
                path.moveTo(screen(point))
                drawing = True
        painter.setPen(_pen(color, width, pen_style))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawPath(path)

    def _draw_points(self, painter, screen, values, color, radius, limit):
        stride = max(1, math.ceil(len(values) / limit))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(color))
        for value in values[::stride]:
            point = _point(value)
            if point is not None:
                painter.drawEllipse(screen(point), radius, radius)

    def _draw_warehouse(self, painter, screen):
        size = 8 if self._compact else 10
        layout = self._snapshot.get("warehouse_layout") or {}
        for zone in layout.get("zones") or ():
            corners = _warehouse_geometry(zone)
            if not corners:
                continue
            verified = layout.get("verified") is True
            color = (TEAL if zone.get("id") == "A" else BLUE) if verified else AMBER
            fill = QColor(color)
            fill.setAlpha(24)
            painter.setBrush(fill)
            painter.setPen(_pen(color, 1.3, Qt.PenStyle.SolidLine if verified else Qt.PenStyle.DashLine))
            painter.drawPolygon(QPolygonF([screen(point) for point in corners]))

        slots = []
        for slot in self._snapshot.get("warehouse") or ():
            point = _point((slot.get("x"), slot.get("y")))
            if point is None:
                continue
            marker = screen(point)
            color = SLOT_COLORS.get(str(slot.get("physical", "")).strip().lower(), SLOT_COLORS["unknown"])
            corners = _warehouse_geometry(slot)
            if corners:
                pixels = [screen(corner) for corner in corners]
                verified = slot.get("survey_confirmed") is True
                stroke = BLUE if slot.get("selected") else color if verified else AMBER
                fill = QColor(color)
                fill.setAlpha(115 if verified else 47)
                painter.setBrush(fill)
                painter.setPen(_pen(stroke, 2.3 if slot.get("selected") else 1.3,
                                    Qt.PenStyle.SolidLine if verified else Qt.PenStyle.DashLine))
                polygon = QPolygonF(pixels)
                painter.drawPolygon(polygon)
                slots.append((polygon.boundingRect(), slot.get("id"), stroke))
                continue
            if self._warehouse_only:
                continue
            if self._live:
                painter.setPen(_pen(color, 1.2))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(marker, 3, 3)
                bounds = QRectF(marker.x() - 3, marker.y() - 3, 6, 6)
                slots.append((bounds, slot.get("id"), color))
                continue
            if slot.get("selected"):
                painter.setPen(_pen(BLUE, 2.2))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawRoundedRect(
                    QRectF(marker.x() - size - 3, marker.y() - size - 3, 2 * size + 6, 2 * size + 6),
                    4,
                    4,
                )
            painter.setPen(_pen(color, 1.3))
            fill = QColor(color)
            fill.setAlpha(110)
            painter.setBrush(fill)
            painter.drawRoundedRect(
                QRectF(marker.x() - size, marker.y() - size, 2 * size, 2 * size),
                3,
                3,
            )
            outer_size = size + 3 if slot.get("selected") else size
            bounds = QRectF(marker.x() - outer_size, marker.y() - outer_size, 2 * outer_size, 2 * outer_size)
            slots.append((bounds, slot.get("id"), color))

        self._draw_slot_labels(painter, screen, slots)

    def _draw_slot_labels(self, painter, screen, slots):
        if not slots:
            return
        viewport = QRectF(self.rect()).adjusted(2, 2, -2, -2)
        center_x = (min(bounds.left() for bounds, _, _ in slots)
                    + max(bounds.right() for bounds, _, _ in slots)) / 2
        occupied = [bounds.adjusted(-2, -2, 2, 2) for bounds, _, _ in slots]
        if not self._warehouse_only and self._layers["pose"]:
            robot = _point(_map_pose(self._snapshot))
            if robot is not None:
                marker = screen(robot)
                occupied.append(QRectF(marker.x() - 16, marker.y() - 16, 32, 32))
        gap = 6
        for bounds, text, color in slots:
            if not text or not viewport.intersects(bounds):
                continue
            text = str(text)
            width, height = self._label_size(painter, text)
            x_positions = (bounds.left() - width - gap, bounds.right() + gap)
            if bounds.center().x() > center_x:
                x_positions = x_positions[::-1]
            centered_y = bounds.center().y() - height / 2
            candidates = (
                QRectF(x, centered_y + offset, width, height)
                for offset in (0, -height - 2, height + 2)
                for x in x_positions
            )
            label = next((
                rect for rect in candidates
                if viewport.contains(rect)
                and not any(rect.intersects(other) for other in occupied)
                and not any(rect.intersects(other) for other in self._label_rects)
            ), None)
            if label is None:
                continue
            left = label.right() < bounds.left()
            painter.setPen(_pen(color))
            painter.drawLine(
                QPointF(bounds.left() if left else bounds.right(), bounds.center().y()),
                QPointF(label.right() if left else label.left(), label.center().y()),
            )
            self._paint_label(painter, label, text, color)

    def _draw_pallets(self, painter, screen):
        survey_complete = (self._snapshot.get("mission") or {}).get("total") is not None
        for pallet in self._snapshot.get("pallets") or ():
            point = _point((pallet.get("x"), pallet.get("y")))
            if point is None:
                continue
            marker = screen(point)
            locked = bool(pallet.get("locked"))
            color = AMBER if locked else "#c0a8ff"
            painter.setPen(_pen(color, 2.2 if locked else 1.3))
            painter.setBrush(QColor("#624931" if locked else "#4f4576"))
            painter.drawRoundedRect(QRectF(marker.x() - 6, marker.y() - 6, 12, 12), 2, 2)
            if locked:
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(marker, 11, 11)
            label = pallet.get("id")
            kind = pallet.get("kind")
            if survey_complete and label and kind in ("A", "B"):
                label = f"{label} · {kind}"
            self._label(painter, marker, label, color, 12 if locked else 8)

    def _draw_home(self, painter, screen):
        point = _point(self._snapshot.get("home"))
        if point is None:
            return
        marker = screen(point)
        painter.setPen(_pen("#b9d4e8", 1.5))
        painter.setBrush(QColor("#293d50"))
        painter.drawPolygon(QPolygonF([
            marker + QPointF(0, -7),
            marker + QPointF(7, 0),
            marker + QPointF(0, 7),
            marker + QPointF(-7, 0),
        ]))
        self._label(painter, marker, "HOME", "#b9d4e8", 8)

    def _draw_goal(self, painter, screen):
        point = _point(self._snapshot.get("goal"))
        if point is None:
            return
        marker = screen(point)
        painter.setPen(_pen(BLUE, 1.5))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(marker, 11, 11)
        painter.drawLine(marker + QPointF(-5, 0), marker + QPointF(5, 0))
        painter.drawLine(marker + QPointF(0, -5), marker + QPointF(0, 5))

    def _draw_robot(self, painter, screen):
        pose = _map_pose(self._snapshot)
        point = _point(pose)
        if point is None:
            return
        marker = screen(point)
        yaw = pose[2] if len(pose) >= 3 else None
        radius = 9 if self._compact else 11
        aura = QColor(TEAL)
        aura.setAlpha(29)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(aura)
        painter.drawEllipse(marker, radius + 5, radius + 5)
        painter.setPen(_pen(TEAL, 1.7))
        painter.setBrush(QColor("#12363e"))
        painter.drawEllipse(marker, radius, radius)
        if isinstance(yaw, (int, float)) and math.isfinite(yaw):
            points = [
                marker + QPointF(math.cos(yaw + angle) * size, -math.sin(yaw + angle) * size)
                for angle, size in ((0, radius - 1), (2.5, radius - 3), (-2.5, radius - 3))
            ]
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(TEAL))
            painter.drawPolygon(QPolygonF(points))
        else:
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(TEAL))
            painter.drawEllipse(marker, 2.5, 2.5)
        if self._live:
            self._label(painter, marker, "ROBOT", TEAL, radius + 6)

    def _label(self, painter, marker, text, color, clearance):
        if not text:
            return
        text = str(text)
        width, height = self._label_size(painter, text)
        x = marker.x() - width / 2
        if not self.rect().adjusted(-width, -height, width, height).contains(marker.toPoint()):
            return
        x = max(4, min(x, self.width() - width - 4))
        candidates = [
            QRectF(x, marker.y() - clearance - height, width, height),
            QRectF(x, marker.y() + clearance, width, height),
        ]
        viewport = QRectF(self.rect()).adjusted(2, 2, -2, -2)
        label = next((
            rect for rect in candidates
            if viewport.contains(rect) and not any(rect.intersects(existing) for existing in self._label_rects)
        ), None)
        if label is None:
            return
        self._paint_label(painter, label, text, color)

    def _label_size(self, painter, text):
        painter.setFont(QFont("Segoe UI", 8 if self._compact else 9, QFont.Weight.DemiBold))
        metrics = painter.fontMetrics()
        return metrics.horizontalAdvance(text) + 8, metrics.height() + 3

    def _paint_label(self, painter, label, text, color):
        self._label_rects.append(label)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#101c2a"))
        painter.drawRoundedRect(label, 3, 3)
        painter.setPen(QColor(color))
        painter.drawText(label, Qt.AlignmentFlag.AlignCenter, text)

    def _draw_scale(self, painter, scale):
        target_meters = 70 / scale
        unit = 10 ** math.floor(math.log10(target_meters))
        multiplier = max((value for value in (1, 2, 5) if value * unit <= target_meters), default=1)
        meters = multiplier * unit
        left = 17
        right = left + meters * scale
        y = self.height() - 14
        painter.setPen(_pen(MUTED))
        painter.drawLine(QPointF(left, y), QPointF(right, y))
        painter.drawLine(QPointF(left, y - 3), QPointF(left, y + 3))
        painter.drawLine(QPointF(right, y - 3), QPointF(right, y + 3))
        painter.setFont(QFont("Segoe UI", 8))
        painter.drawText(QPointF(left, y - 6), f"{meters:g} m")


class MapView(QWidget):
    """A map with independent layers and a viewport for a shared state snapshot."""

    def __init__(self, parent=None, *, compact=False, live=False):
        super().__init__(parent)
        self.setObjectName("MapView")
        self._live = live
        self._canvas = _MapCanvas(compact, self, live=live)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        overview = compact and live
        layout.setSpacing(5 if overview else 7)
        toolbar = QHBoxLayout()
        toolbar.setSpacing(4 if overview else 6)

        fit = QPushButton("Vừa khung")
        fit.setToolTip("Khôi phục tâm và mức thu phóng ban đầu")
        fit.clicked.connect(self._canvas.fit_view)
        toolbar.addWidget(fit)
        for text, name, factor in (("−", "Thu nhỏ", 1 / 1.25), ("+", "Phóng to", 1.25)):
            button = QPushButton(text)
            button.setAccessibleName(name)
            button.setToolTip(name)
            button.setFixedWidth(31 if overview else 37)
            button.clicked.connect(lambda checked=False, step=factor: self._canvas.zoom(step))
            toolbar.addWidget(button)
        follow = QPushButton("Theo robot")
        follow.setCheckable(True)
        follow.setStyleSheet("QPushButton:checked { color: #8af6e8; background: #19343c; border-color: #4a8286; }")
        follow.setToolTip("Đặt vị trí robot ở tâm bản đồ")
        follow.toggled.connect(self._canvas.set_following)
        self._canvas.following_changed.connect(follow.setChecked)
        toolbar.addWidget(follow)
        toolbar.addStretch()

        layers = QToolButton()
        layers.setText("Lớp" if overview else "Lớp hiển thị")
        layers.setAccessibleName("Lớp hiển thị")
        layers.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        menu = QMenu(layers)
        menu.setStyleSheet("""
            QMenu { background: #162437; color: #e6eef9; border: 1px solid #314962; }
            QMenu::item { padding: 6px 14px 6px 27px; }
            QMenu::item:selected { background: #2a425c; }
        """)
        for key, label, _visible in LAYERS:
            action = menu.addAction(label)
            action.setCheckable(True)
            action.setChecked(self._canvas.layer_visible(key))
            action.toggled.connect(lambda checked, layer=key: self._canvas.set_layer(layer, checked))
        layers.setMenu(menu)
        toolbar.addWidget(layers)
        layout.addLayout(toolbar)
        layout.addWidget(self._canvas, 1)

        footer = QHBoxLayout()
        footer.setSpacing(6 if live else 10)
        self._coordinates = QLabel("X —     Y —     Yaw —")
        self._coordinates.setObjectName("MapCoordinates")
        self._coordinates.setStyleSheet("color: #b7c9da; font-family: Consolas; font-size: 11px;")
        self._coordinates.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        if live:
            self._coordinates.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            self._coordinates.setMinimumWidth(125)
            footer.addWidget(self._coordinates, 1)
            self._scan_summary = QLabel()
            self._warehouse_summary = QLabel()
            for summary in (self._scan_summary, self._warehouse_summary):
                summary.setObjectName("tiny")
                footer.addWidget(summary)
        else:
            footer.addWidget(self._coordinates)
            footer.addStretch()
        if not compact:
            legend = QLabel(
                '<span style="color:#59aaff">●</span> Đường đi hiện tại&nbsp;&nbsp;'
                '<span style="color:#57e3d4">●</span> Quỹ đạo đã đi'
            )
            legend.setToolTip("Đường xanh dương nét đứt là kế hoạch. Đường xanh ngọc nét chấm là quỹ đạo.")
            legend.setObjectName("MapLegend")
            footer.addWidget(legend)
        layout.addLayout(footer)

    def set_snapshot(self, snapshot: dict):
        """Display map-frame values from the latest snapshot."""
        self._canvas.set_snapshot(snapshot)
        pose = _map_pose(snapshot)
        point = _point(pose)
        if self._live:
            self._render_map_availability(snapshot)
        if point is None:
            if self._live:
                self._coordinates.setText("Robot · chờ tọa độ")
                self._coordinates.setToolTip("Chưa nhận được tọa độ robot trong khung bản đồ từ Pi.")
            else:
                self._coordinates.setText("X —     Y —     Yaw —")
            return
        yaw = pose[2] if len(pose) >= 3 else None
        heading = f"{math.degrees(yaw):.1f}°" if isinstance(yaw, (int, float)) and math.isfinite(yaw) else "—"
        if self._live:
            self._coordinates.setText(f"X {point.x():.2f} · Y {point.y():.2f} m · {heading}")
            self._coordinates.setToolTip(
                f"Robot · {_map_frame(snapshot)}\nX {point.x():.3f} m, Y {point.y():.3f} m, góc {heading}"
            )
        else:
            self._coordinates.setText(f"X {point.x():.2f} m     Y {point.y():.2f} m     Yaw {heading}")

    def _render_map_availability(self, snapshot):
        points = _map_scan(snapshot)
        scan_state = snapshot.get("scan_state")
        if (snapshot.get("scan_frame") or "map") != _map_frame(snapshot):
            scan_state = "FRAME_MISMATCH"
        scan_text, scan_hint = {
            "MISSING": ("chờ /scan", "Pi chưa nhận được dữ liệu LaserScan."),
            "NO_TF": ("chờ TF", "Pi chưa quy đổi được LaserScan sang khung bản đồ tại thời điểm đo."),
            "STALE": ("dữ liệu cũ", "LiDAR đã quá hạn, điểm quét cũ được ẩn."),
            "NO_POINTS": ("0 điểm", "Lần quét mới chưa có điểm hợp lệ để vẽ."),
            "FRAME_MISMATCH": ("lệch khung", "Điểm LiDAR khác khung bản đồ nên được ẩn."),
        }.get(scan_state, ("chờ điểm", "Chưa nhận điểm LiDAR trong khung bản đồ từ Pi."))
        if points:
            scan_text = str(len(points))
            scan_hint = f"{len(points)} điểm LiDAR đã được Pi quy đổi sang khung bản đồ."
        self._scan_summary.setText(f"LiDAR · {scan_text}")
        self._scan_summary.setToolTip(scan_hint)
        self._scan_summary.setStyleSheet(f"color: {AMBER if points else MUTED};")
        slots = {
            slot.get("id") for slot in snapshot.get("warehouse") or ()
            if _point((slot.get("x"), slot.get("y"))) is not None
        }
        matched = _warehouse_frame_matches(snapshot)
        kho = f"{len(slots)}/4" if matched else "lệch khung"
        self._warehouse_summary.setText(f"Kho · {kho}")
        self._warehouse_summary.setToolTip(
            "Số ô có tọa độ từ Pi. Mở trang Kho hàng để xem tọa độ và kích thước từng ô."
            if matched else "Điểm ô kho khác khung bản đồ nên được ẩn."
        )
        self._warehouse_summary.setStyleSheet(f"color: {TEAL if slots and matched else MUTED};")


class WarehouseMap(QWidget):
    """Scaled map-frame footprints from the warehouse node's current layout."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._canvas = _MapCanvas(compact=True, parent=self, warehouse_only=True)
        self._canvas.setMinimumHeight(230)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        tools = QHBoxLayout()
        self._source = QLabel("Chờ dữ liệu kho")
        self._source.setObjectName("tiny")
        self._source.setWordWrap(True)
        tools.addWidget(self._source, 1)
        fit = QPushButton("Vừa khung")
        fit.clicked.connect(self._canvas.fit_view)
        tools.addWidget(fit)
        layout.addLayout(tools)
        layout.addWidget(self._canvas)

    def set_snapshot(self, snapshot):
        layout = snapshot.get("warehouse_layout") or {}
        if snapshot.get("snapshot_stale") and layout.get("zones"):
            text = "Dữ liệu kho cũ · Chờ Orange Pi cập nhật"
        elif layout.get("verified") is True:
            text = f"Bố trí kho đã xác nhận · Khung {layout.get('frame') or 'map'} · Kích thước theo mét"
        elif layout.get("zones"):
            text = f"Bố trí xem trước · Khung {layout.get('frame') or 'map'} · Chờ khảo sát xác nhận"
        else:
            text = "Chờ dữ liệu từ /robot_task/virtual_warehouse_markers"
        self._source.setText(text)
        self._canvas.set_snapshot(snapshot)
