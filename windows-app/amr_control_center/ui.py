import csv
import math
import re
from datetime import datetime
from time import monotonic

from PySide6.QtCore import QPointF, QSize, Qt, QTimer
from PySide6.QtGui import QColor, QIcon, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QAbstractItemView, QButtonGroup, QCheckBox, QComboBox, QFileDialog, QFrame,
    QGridLayout, QHBoxLayout, QHeaderView, QLabel, QMainWindow, QMessageBox, QProgressBar,
    QPushButton, QScrollArea, QSizePolicy, QStackedWidget, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from .demo import DemoBackend, SCENARIOS
from .map_view import MapView, WarehouseMap


APP_NAME = "AMR Đồ án"
UNKNOWN = "Chưa xác định"
WAREHOUSE_SLOTS = ("A11", "A21", "B11", "B21")
READINESS = {
    "INITIALIZING": ("Đang khởi tạo", "info"),
    "WAITING_DEVICE": ("Chờ thiết bị", "warn"),
    "READY": ("Sẵn sàng", "good"),
    "RUNNING": ("Đang làm việc", "info"),
    "STOPPED": ("Đã dừng", "warn"),
    "RESETTING": ("Đang reset", "warn"),
    "FAULT": ("Gặp lỗi", "bad"),
    "COMPLETE": ("Hoàn thành", "good"),
}
LIVE_PHASES = {
    "WAITING": ("Đang chờ app", "info"),
    "STARTING": ("Đang khởi tạo", "info"),
    "READY": ("Sẵn sàng", "good"),
    "RUNNING": ("Đang làm việc", "info"),
    "STOPPING": ("Đang xác minh dừng", "warn"),
    "PAUSED": ("Đã tạm dừng", "warn"),
    "STOPPED": ("Đã dừng", "warn"),
    "FAULT": ("Gặp lỗi", "bad"),
    "RESETTING": ("Đang tạo phiên mới", "warn"),
    "COMPLETE": ("Hoàn thành", "good"),
}
PHYSICAL = {
    "UNKNOWN": ("Chưa khảo sát", "#65778b", "#202b39"),
    "EMPTY": ("Trống", "#bdc8d3", "#263646"),
    "OCCUPIED": ("Có hàng", "#6de1a0", "#15332a"),
    "OBSTACLE": ("Có vật cản", "#ff999e", "#3d272e"),
}
ROUTES = (
    ("Tổng quan", "overview"),
    ("Bản đồ SLAM", "map"),
    ("Nhiệm vụ", "mission"),
    ("Kho hàng", "warehouse"),
    ("Thiết bị", "nodes"),
    ("Cảm biến", "sensors"),
    ("Nhật ký", "logs"),
    ("Cài đặt", "settings"),
)
LIVE_ROUTES = (0, 3, 5, 6, 7)
LOG_FIELDS = ("time", "level", "node", "code", "message", "mission", "pallet", "destination", "recovery")
LOG_HEADERS = (
    "Thời gian", "Mức", "Node", "Mã", "Nội dung", "Nhiệm vụ",
    "Pallet", "Ô kho", "Khôi phục",
)
NODE_FIELDS = ("name", "package", "state", "lifecycle", "topic", "last_seen", "hz", "error", "recovery", "scope")
NODE_HEADERS = (
    "Node", "Package", "Tiến trình", "Lifecycle", "Topic", "Nhận gần nhất",
    "Hz", "Lỗi", "Khôi phục", "Phạm vi restart",
)


def text_or(value, missing="—"):
    return missing if value is None or value == "" else str(value)


def cargo_type(kind):
    return f"Hàng {kind}" if kind in ("A", "B") else UNKNOWN


def point_text(x, y):
    if x is None or y is None:
        return UNKNOWN
    return f"{x:.2f}, {y:.2f} m"


def warehouse_position(slot):
    x, y, yaw = (slot.get(key) for key in ("x", "y", "yaw"))
    if x is None or y is None:
        return "Chờ tọa độ từ Pi"
    position = f"X {x:.3f} m · Y {y:.3f} m"
    if yaw is not None:
        position += f" · Góc {math.degrees(yaw):.1f}°"
    return position


def label(text="", role="muted", wrap=False):
    widget = QLabel(text)
    widget.setObjectName(role)
    widget.setTextFormat(Qt.TextFormat.PlainText)
    widget.setWordWrap(wrap)
    return widget


def set_badge(widget, text, tone=""):
    widget.setText(text)
    if widget.property("tone") != tone:
        widget.setProperty("tone", tone)
        widget.style().unpolish(widget)
        widget.style().polish(widget)


def badge(text="", tone=""):
    widget = label(role="badge")
    widget.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)
    set_badge(widget, text, tone)
    return widget


def panel(title=None, margins=14, gap=9):
    frame = QFrame()
    frame.setObjectName("panel")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(margins, margins, margins, margins)
    layout.setSpacing(gap)
    if title:
        layout.addWidget(label(title, "cardTitle"))
    return frame, layout


def horizontal(gap=8):
    layout = QHBoxLayout()
    layout.setSpacing(gap)
    return layout


def divider():
    widget = QFrame()
    widget.setObjectName("divider")
    widget.setFixedHeight(1)
    return widget


def button(text, action, role=None):
    result = QPushButton(text)
    result.setCursor(Qt.CursorShape.PointingHandCursor)
    if role:
        result.setObjectName(role)
    result.clicked.connect(action)
    return result


def row_label(layout, row, title, role="detailValue"):
    layout.addWidget(label(title, "sectionLabel"), row, 0)
    value = label("—", role, wrap=True)
    value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    layout.addWidget(value, row, 1)
    return value


def nav_icon(key, tint="#91a9c2"):
    pixmap = QPixmap(38, 38)
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    pen = QPen(QColor(tint), 1.4)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    painter.setPen(pen)
    if key == "overview":
        for x, y in ((3, 3), (11, 3), (3, 11), (11, 11)):
            painter.drawRoundedRect(x, y, 5, 5, 1, 1)
    elif key == "map":
        painter.drawLine(2, 4, 7, 2)
        painter.drawLine(7, 2, 12, 5)
        painter.drawLine(12, 5, 17, 3)
        painter.drawLine(17, 3, 17, 14)
        painter.drawLine(17, 14, 12, 16)
        painter.drawLine(12, 16, 7, 13)
        painter.drawLine(7, 13, 2, 15)
        painter.drawLine(2, 15, 2, 4)
        painter.drawLine(7, 2, 7, 13)
        painter.drawLine(12, 5, 12, 16)
    elif key in ("mission", "logs"):
        painter.drawRoundedRect(4, 2, 11, 15, 2, 2)
        for y in (6, 9, 12):
            painter.drawLine(7, y, 12, y)
    elif key == "warehouse":
        painter.drawLine(2, 7, 9, 2)
        painter.drawLine(9, 2, 16, 7)
        painter.drawLine(2, 7, 2, 16)
        painter.drawLine(16, 7, 16, 16)
        painter.drawLine(2, 16, 16, 16)
        painter.drawRect(6, 9, 6, 7)
    elif key == "nodes":
        painter.drawRoundedRect(3, 3, 13, 5, 1, 1)
        painter.drawRoundedRect(3, 11, 13, 5, 1, 1)
        painter.drawPoint(6, 6)
        painter.drawPoint(6, 14)
    elif key == "sensors":
        for a, b in zip(((2, 10), (6, 10), (8, 4), (11, 15), (13, 9)),
                        ((6, 10), (8, 4), (11, 15), (13, 9), (17, 9))):
            painter.drawLine(QPointF(*a), QPointF(*b))
    elif key == "settings":
        painter.drawLine(4, 3, 4, 16)
        painter.drawLine(9, 3, 9, 16)
        painter.drawLine(14, 3, 14, 16)
        painter.setBrush(QColor("#101925"))
        for x, y in ((4, 7), (9, 12), (14, 8)):
            painter.drawEllipse(QPointF(x, y), 2, 2)
    else:
        painter.drawRoundedRect(3, 5, 13, 10, 3, 3)
        painter.drawLine(9, 5, 9, 2)
        painter.drawPoint(9, 1)
        painter.drawLine(6, 10, 7, 10)
        painter.drawLine(12, 10, 13, 10)
        painter.drawLine(6, 16, 6, 17)
        painter.drawLine(13, 16, 13, 17)
    painter.end()
    return QIcon(pixmap)


def make_table(headers, widths, height):
    table = QTableWidget(0, len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.setAlternatingRowColors(True)
    table.setShowGrid(False)
    table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
    table.verticalHeader().hide()
    table.verticalHeader().setDefaultSectionSize(33)
    table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
    table.horizontalHeader().setStretchLastSection(True)
    for column, width in enumerate(widths):
        table.setColumnWidth(column, width)
    table.setMinimumHeight(height)
    table.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
    return table


def fill_table(table, rows, row_ids=None, tone_column=None, row_tones=None):
    rows = tuple(tuple(text_or(value) for value in row) for row in rows)
    if getattr(table, "_displayed_rows", None) == (rows, row_ids, row_tones):
        return
    table._displayed_rows = (rows, row_ids, row_tones)
    prior = table.item(table.currentRow(), 0)
    prior_id = prior.data(Qt.ItemDataRole.UserRole) if prior else None
    table.blockSignals(True)
    table.setUpdatesEnabled(False)
    try:
        table.setRowCount(len(rows))
        selected = -1
        for row_index, row_values in enumerate(rows):
            row_id = row_ids[row_index] if row_ids is not None else row_values[0]
            if row_id == prior_id:
                selected = row_index
            for column, value in enumerate(row_values):
                item = QTableWidgetItem(value)
                item.setToolTip(value)
                if column == 0:
                    item.setData(Qt.ItemDataRole.UserRole, row_id)
                if column == tone_column:
                    tone = row_tones[row_index] if row_tones is not None else value
                    color = {"ERROR": "#ff9ca5", "WARN": "#ffd39a", "INFO": "#85caff",
                             "GOOD": "#8cead8"}.get(tone)
                    if color:
                        item.setForeground(QColor(color))
                table.setItem(row_index, column, item)
        if selected != -1 and selected != table.currentRow():
            table.selectRow(selected)
    finally:
        table.setUpdatesEnabled(True)
        table.blockSignals(False)


class SlotTile(QFrame):
    def __init__(self, slot_id, expanded=False):
        super().__init__()
        self.slot_id = slot_id
        self.expanded = expanded
        self.setObjectName("slotTile")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(5)
        top = horizontal(7)
        top.addWidget(label(slot_id, "cardTitle"))
        top.addStretch()
        self.selected = badge("ĐÍCH", "info")
        top.addWidget(self.selected)
        layout.addLayout(top)
        self.state = label("", "detailValue", wrap=True)
        layout.addWidget(self.state)
        if expanded:
            grid = QGridLayout()
            grid.setHorizontalSpacing(12)
            grid.setVerticalSpacing(6)
            self.contents = [row_label(grid, i, field) for i, field in enumerate((
                "Loại kho", "Pallet đang chứa", "Pallet dự kiến", "Tọa độ",
                "Vật cản", "Cập nhật",
            ))]
            layout.addLayout(grid)
            self.dimensions = label("", "tiny", wrap=True)
            layout.addWidget(self.dimensions)
        self.update_status({})

    def update_status(self, slot, *, live=False, frame=None, stale=False):
        physical = slot.get("physical")
        state, color, background = PHYSICAL.get(physical, PHYSICAL["UNKNOWN"])
        if live and (physical is None or (physical == "UNKNOWN" and not slot.get("survey_confirmed"))):
            state = "Chưa có dữ liệu"
        elif live and stale and physical in ("EMPTY", "OCCUPIED", "OBSTACLE"):
            state += " · dữ liệu cũ"
        selected = bool(slot.get("selected"))
        border = "#59aaff" if selected else color
        appearance = (state, selected)
        if getattr(self, "_appearance", None) != appearance:
            self._appearance = appearance
            self.setStyleSheet(
                f"QFrame#slotTile {{ background: {background}; border: 1px solid {border}; "
                "border-radius: 8px; }"
            )
            self.selected.setVisible(selected)
            self.state.setText(state)
            text_color = "#a8b9cb" if physical in (None, "UNKNOWN") else color
            self.state.setStyleSheet(f"color: {text_color};")
        if self.expanded:
            values = (
                slot.get("kind") or (None if live else self.slot_id[0]), slot.get("cargo"), slot.get("incoming"),
                warehouse_position(slot) if live else point_text(slot.get("x"), slot.get("y")),
                slot.get("obstacle"), slot.get("updated_at"),
            )
            for cell, value in zip(self.contents, values):
                cell.setText(text_or(value))
            depth, width = slot.get("depth_m"), slot.get("width_m")
            known_size = isinstance(depth, (float, int)) and isinstance(width, (float, int))
            self.dimensions.setVisible(known_size)
            if known_size:
                self.dimensions.setText(f"Rộng {width:.2f} m  ·  Sâu {depth:.2f} m")
        if live:
            coords = warehouse_position(slot)
            self.setToolTip(f"{self.slot_id} · {frame or 'map'}\n{coords}")


class ControlCenter(QMainWindow):
    def __init__(self, backend=None, *, live=False, port="COM6"):
        super().__init__()
        self.live = live
        if backend is None:
            if live:
                from .live import LiveBackend

                backend = LiveBackend(port=port)
            else:
                backend = DemoBackend()
        self.backend = backend
        self.snapshot = {}
        self.latest_snapshot = {}
        self.port = port
        self.pending = {}
        self.last_link_state = None
        self.metric_tone = None
        self.last_seen = None
        self.last_tick = monotonic()
        self.setWindowTitle(APP_NAME)
        self.setWindowIcon(nav_icon("brand", "#57e3d4"))
        if self.live:
            self.setMinimumSize(960, 580)
            desktop = self.screen().availableGeometry()
            self.resize(min(1366, desktop.width() - 24), min(850, desktop.height() - 48))
        else:
            self.resize(1440, 900)
            self.setMinimumSize(950, 620)
        self._build()
        self.refresh()
        self.timer = QTimer(self)
        self.timer.setInterval(220)
        self.timer.timeout.connect(self._tick)
        self.timer.start()

    def _build(self):
        root = QWidget()
        root.setObjectName("workspace")
        self.setCentralWidget(root)
        layout = QHBoxLayout(root)
        layout.setSpacing(0)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self._sidebar())

        right = QVBoxLayout()
        right.setSpacing(0)
        right.addWidget(self._topbar())
        self.stale = QFrame()
        self.stale.setObjectName("notice")
        stale_layout = QHBoxLayout(self.stale)
        stale_layout.setContentsMargins(12, 4, 12, 4)
        self.stale_text = label("", "noticeText", wrap=True)
        stale_layout.addWidget(self.stale_text)
        right.addWidget(self.stale)
        self.pages = QStackedWidget()
        self.pages.setObjectName("pages")
        self.pages.currentChanged.connect(lambda _index: self._render_page())
        self.route_pages = {}
        right.addWidget(self.pages, 1)
        receipt = "" if self.live else "Chưa gửi lệnh DEMO"
        self.receipt = label(receipt, "tiny", wrap=True)
        self.receipt.setContentsMargins(*(13, 3, 13, 4) if self.live else (20, 6, 20, 8))
        right.addWidget(self.receipt)
        self.receipt.setVisible(bool(receipt))
        layout.addLayout(right, 1)

        pages = (
            self._overview, self._map, self._mission, self._warehouse, self._nodes,
            self._sensors, self._logs, self._settings,
        )
        for route in self._routes():
            pages[route]()
        self.nav_buttons[0].setChecked(True)
        self.stale.hide()

    def _sidebar(self):
        frame = QFrame()
        frame.setObjectName("sidebar")
        frame.setFixedWidth(188 if self.live else 220)
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(13, 16, 13, 15)
        layout.setSpacing(6)
        brand = QFrame()
        brand.setObjectName("brand")
        brand_layout = horizontal(8)
        brand_layout.setContentsMargins(9, 10, 8, 10)
        logo = QLabel()
        logo.setPixmap(nav_icon("brand", "#57e3d4").pixmap(QSize(27, 27), 2))
        brand_layout.addWidget(logo)
        brand_layout.addWidget(label(APP_NAME, "brandTitle"), 1)
        brand.setLayout(brand_layout)
        layout.addWidget(brand)
        layout.addSpacing(8)
        group = QButtonGroup(self)
        self.nav_buttons = {}
        for index in self._routes():
            name, icon = ROUTES[index]
            nav = button(f"  {name}", lambda checked=False, i=index: self._navigate(i), "navButton")
            nav.setCheckable(True)
            nav.setIcon(nav_icon(icon))
            nav.setIconSize(QSize(18, 18))
            nav.setAccessibleName(name)
            group.addButton(nav, index)
            self.nav_buttons[index] = nav
            layout.addWidget(nav)
        layout.addStretch()
        if not self.live:
            layout.addWidget(badge("DEMO", "warn"), alignment=Qt.AlignmentFlag.AlignLeft)
        return frame

    def _routes(self):
        return LIVE_ROUTES if self.live else range(len(ROUTES))

    def _topbar(self):
        frame = QFrame()
        frame.setObjectName("topbar")
        layout = QHBoxLayout(frame)
        layout.setContentsMargins(*(12, 5, 12, 5) if self.live else (20, 9, 20, 9))
        layout.setSpacing(6 if self.live else 8)
        self.link_badge = badge()
        self.port_badge = badge()
        self.ros_badge = badge()
        for item in (self.link_badge, self.port_badge, self.ros_badge):
            layout.addWidget(item)
        if not self.live:
            self.mode_badge = badge()
            layout.addWidget(self.mode_badge)
        layout.addStretch()
        if self.live:
            self.control_buttons = {}
            for command, name, role in (
                ("START", "START", "start"),
                ("STOP", "■  STOP", "stop"),
                ("RESET", "RESET", None),
            ):
                action = button(name, lambda checked=False, cmd=command: self._send_live_control(cmd), role)
                action.setEnabled(False)
                layout.addWidget(action)
                self.control_buttons[command] = action
        return frame

    def _page(self, index, actions=False):
        title, _icon = ROUTES[index]
        live_overview = self.live and index == 0
        scroll = QScrollArea()
        scroll.setObjectName("pageScroll")
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setWidgetResizable(True)
        body = QWidget()
        body.setObjectName("pageBody")
        body.setMinimumWidth(680)
        layout = QVBoxLayout(body)
        layout.setContentsMargins(*(12, 6, 12, 6) if live_overview else (20, 15, 20, 8))
        layout.setSpacing(7 if live_overview else 12)
        head = horizontal()
        title_label = label(title, "pageTitle")
        if live_overview:
            intro = horizontal()
            intro.addWidget(title_label)
            self.boot_badge = badge()
            intro.addWidget(self.boot_badge, alignment=Qt.AlignmentFlag.AlignVCenter)
            self.start_note = label("", "tiny")
            self.start_note.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            intro.addWidget(self.start_note, 1)
            head.addLayout(intro, 1)
        else:
            head.addWidget(title_label, 1)
        if actions and self.live:
            self.quick_ping = button("PING", lambda: self._send("PING"))
            self.quick_link = button("Kết nối", self._toggle_link, "start")
            for action in (self.quick_ping, self.quick_link):
                head.addWidget(action, alignment=Qt.AlignmentFlag.AlignVCenter)
        elif actions:
            self.start_button = button("▶  START", lambda: self._send("START"), "start")
            self.stop_button = button("■  STOP", lambda: self._send("STOP"), "stop")
            self.reset_button = button("↻  RESET", lambda: self._send("RESET"))
            for action, tip in (
                (self.start_button, "Bắt đầu hoặc tiếp tục phiên DEMO"),
                (self.stop_button, "Tạm dừng và giữ nguyên vị trí, tuyến đường và nhiệm vụ"),
                (self.reset_button, "Khởi tạo lại toàn bộ phiên DEMO"),
            ):
                action.setToolTip(tip)
                head.addWidget(action, alignment=Qt.AlignmentFlag.AlignVCenter)
        layout.addLayout(head)
        scroll.setWidget(body)
        scroll.setProperty("route", index)
        self.route_pages[index] = scroll
        self.pages.addWidget(scroll)
        return layout

    def _metric(self, name):
        frame, layout = panel(margins=8 if self.live else 12, gap=2 if self.live else 4)
        frame.setMinimumHeight(68 if self.live else 90)
        layout.addWidget(label(name, "sectionLabel"))
        value = label("—", "value", wrap=True)
        detail = label("", "tiny", wrap=True)
        if self.live:
            detail.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            detail.setMaximumHeight(detail.fontMetrics().lineSpacing() * 2)
        layout.addWidget(value)
        layout.addWidget(detail)
        return frame, value, detail

    def _overview(self):
        layout = self._page(0, actions=True)
        metrics = QGridLayout()
        metrics.setHorizontalSpacing(8 if self.live else 10)
        self.metrics = []
        for index, title in enumerate(("TRẠNG THÁI ROBOT", "TIẾN ĐỘ CẤT HÀNG", "MỤC TIÊU KHẢO SÁT", "CƠ CẤU NÂNG")):
            frame, value, detail = self._metric(title)
            self.metrics.append((value, detail))
            metrics.setColumnStretch(index, 1)
            metrics.addWidget(frame, 0, index)
        layout.addLayout(metrics)

        middle = horizontal(8 if self.live else 12)
        map_card, map_layout = panel(margins=8 if self.live else 10, gap=5 if self.live else 6)
        map_header = horizontal()
        map_header.addWidget(label("Bản đồ SLAM", "cardTitle"))
        map_header.addStretch()
        if not self.live:
            map_header.addWidget(button("Mở bản đồ ↗", lambda: self._navigate(1)))
        map_layout.addLayout(map_header)
        self.mini_map = MapView(compact=True, live=self.live)
        self.mini_map.setMinimumHeight(220 if self.live else 282)
        map_layout.addWidget(self.mini_map, 1)
        middle.addWidget(map_card, 5)
        mission_card, mission_layout = panel(
            "Nhiệm vụ", margins=8 if self.live else 13, gap=5 if self.live else 7,
        )
        mission_card.setMinimumWidth(180 if self.live else 232)
        self.overview_mission = self._mission_details(mission_layout, overview=True)
        middle.addWidget(mission_card, 3)
        if self.live:
            middle.addWidget(self._overview_nodes_card(), 3)
        layout.addLayout(middle, 3)

        lower = horizontal(12)
        stock_card, stock_layout = panel("Kho hàng", margins=8 if self.live else 12, gap=5 if self.live else 7)
        slots = QGridLayout()
        slots.setSpacing(6)
        self.mini_slots = {}
        for index, slot_id in enumerate(WAREHOUSE_SLOTS):
            tile = SlotTile(slot_id)
            row, column = (0, index) if self.live else divmod(index, 2)
            slots.addWidget(tile, row, column)
            if self.live:
                slots.setColumnStretch(column, 1)
            self.mini_slots[slot_id] = tile
        stock_layout.addLayout(slots, 1)
        if self.live:
            layout.addWidget(stock_card)
            return
        lower.addWidget(stock_card, 4)

        nodes_card, nodes_layout = panel("Trạng thái node", margins=12, gap=7)
        self.mini_node_summary = badge()
        nodes_layout.addWidget(self.mini_node_summary)
        self.mini_nodes = [label("", "tiny", wrap=True) for _ in range(3)]
        for node in self.mini_nodes:
            nodes_layout.addWidget(node)
        nodes_layout.addStretch()
        nodes_layout.addWidget(button("Xem thiết bị ↗", lambda: self._navigate(4)))
        lower.addWidget(nodes_card, 3)
        log_card, log_layout = panel("Hoạt động gần đây", margins=12, gap=7)
        self.mini_logs = [label("", "tiny", wrap=True) for _ in range(3)]
        for log in self.mini_logs:
            log_layout.addWidget(log)
        log_layout.addStretch()
        log_layout.addWidget(button("Mở nhật ký ↗", lambda: self._navigate(6)))
        lower.addWidget(log_card, 4)
        layout.addLayout(lower)

    def _overview_nodes_card(self):
        frame, layout = panel("Node ROS 2", margins=8, gap=5)
        frame.setMinimumWidth(174)
        self.mini_node_summary = label("Chờ dữ liệu ROS 2", "tiny", wrap=True)
        layout.addWidget(self.mini_node_summary)
        self.overview_nodes = make_table(("Node", "Trạng thái"), (130, 118), 158)
        self.overview_nodes.setAccessibleName("Trạng thái các node ROS 2")
        self.overview_nodes.setWordWrap(False)
        self.overview_nodes.verticalHeader().setDefaultSectionSize(24)
        self.overview_nodes.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        self.overview_nodes.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.overview_nodes, 1)
        return frame

    def _map(self):
        layout = self._page(1)
        frame, inner = panel(margins=10)
        self.full_map = MapView(live=self.live)
        self.full_map.setMinimumHeight(470)
        inner.addWidget(self.full_map, 1)
        layout.addWidget(frame, 1)

    def _mission_details(self, layout, *, overview=False):
        mission = label("—", "tiny", wrap=True)
        stage = label("—", "stage", wrap=True)
        raw = label("—", "mono", wrap=True)
        raw.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(mission)
        layout.addWidget(stage)
        layout.addWidget(raw)
        layout.addWidget(divider())
        grid = QGridLayout()
        grid.setColumnStretch(1, 1)
        grid.setVerticalSpacing(3 if self.live else 5)
        mission_fields = (("pallet_id", "Pallet"), ("kind", "Loại hàng"), ("destination", "Ô đích"))
        if not self.live:
            mission_fields += (("count_a", "Hàng A"), ("count_b", "Hàng B"), ("remaining", "Còn lại"))
        fields = {
            key: row_label(grid, i, title)
            for i, (key, title) in enumerate(mission_fields)
        }
        layout.addLayout(grid)
        if overview:
            survey = QFrame()
            survey.setObjectName("inset")
            survey_layout = QVBoxLayout(survey)
            survey_layout.setContentsMargins(9, 7, 9, 7)
            survey_layout.setSpacing(4)
            survey_layout.addWidget(label("Pallet sau khảo sát", "sectionLabel"))
            self.survey_pallets = label("Chờ khảo sát", "detailValue", wrap=True)
            self.survey_pallets.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            survey_layout.addWidget(self.survey_pallets)
            layout.addWidget(survey)
        layout.addStretch()
        progress = QProgressBar()
        progress.setTextVisible(False)
        progress.setAccessibleName("Tiến độ cất hàng")
        caption = label("", "tiny", wrap=True)
        layout.addWidget(progress)
        layout.addWidget(caption)
        if overview and not self.live:
            layout.addWidget(button("Chi tiết nhiệm vụ ↗", lambda: self._navigate(2)))
        return mission, stage, raw, fields, progress, caption

    def _mission(self):
        layout = self._page(2)
        summary, summary_layout = panel("Trạng thái nhiệm vụ")
        self.mission_details = self._mission_details(summary_layout)
        layout.addWidget(summary)
        frame, inner = panel("Pallet nguồn")
        self.pallet_caption = label("", "tiny", wrap=True)
        inner.addWidget(self.pallet_caption)
        self.pallet_table = make_table(
            ("ID", "Loại hàng", "Tọa độ map", "Trạng thái", "Đã chọn", "Đã khóa", "Ô đích", "Thời gian", "Kết quả"),
            (65, 96, 117, 144, 75, 75, 68, 87, 110), 230,
        )
        inner.addWidget(self.pallet_table)
        layout.addWidget(frame, 1)

    def _warehouse(self):
        layout = self._page(3)
        if self.live:
            diagram, content = panel("Sơ đồ kho")
            self.warehouse_map = WarehouseMap()
            content.addWidget(self.warehouse_map)
            layout.addWidget(diagram)
        grid = QGridLayout()
        grid.setSpacing(12)
        self.warehouse_slots = {}
        for column, group in enumerate("AB"):
            box, inner = panel(f"Kho {group}")
            for slot_id in (slot for slot in WAREHOUSE_SLOTS if slot.startswith(group)):
                tile = SlotTile(slot_id, expanded=True)
                self.warehouse_slots[slot_id] = tile
                inner.addWidget(tile)
            grid.setColumnStretch(column, 1)
            grid.addWidget(box, 0, column)
        layout.addLayout(grid)
        legend, inner = panel("Chú giải")
        colors = horizontal()
        for info, color, _bg in PHYSICAL.values():
            tag = badge(info)
            tag.setStyleSheet(f"color: {color};")
            colors.addWidget(tag)
        colors.addWidget(badge("Viền xanh dương · Đích đã chọn", "info"))
        colors.addStretch()
        inner.addLayout(colors)
        layout.addWidget(legend)
        layout.addStretch()

    def _nodes(self):
        layout = self._page(4)
        box, inner = panel("Thành phần hệ thống")
        self.node_table = make_table(NODE_HEADERS, (137, 138, 97, 88, 132, 120, 56, 170, 130, 145), 340)
        self.node_table.itemSelectionChanged.connect(self._node_selected)
        inner.addWidget(self.node_table, 1)
        layout.addWidget(box, 1)
        detail, details = panel("Thông tin thành phần" if self.live else "Thông tin khởi động lại")
        self.node_summary = label("Chọn một thành phần trong bảng.", "detailValue", wrap=True)
        self.node_diagnostics = label("", "tiny", wrap=True)
        details.addWidget(self.node_summary)
        details.addWidget(self.node_diagnostics)
        if not self.live:
            tools = horizontal()
            tools.addStretch()
            self.restart_button = button("↻  Restart thành phần DEMO", self._restart_selected)
            self.restart_button.setEnabled(False)
            tools.addWidget(self.restart_button)
            details.addLayout(tools)
        layout.addWidget(detail)

    def _sensors(self):
        layout = self._page(5)
        box, inner = panel("Dữ liệu cảm biến và truyền động")
        self.sensor_table = make_table(("Thông số", "Giá trị"), (310, 280), 490)
        inner.addWidget(self.sensor_table, 1)
        layout.addWidget(box, 1)

    def _logs(self):
        layout = self._page(6)
        box, inner = panel("Bộ lọc sự kiện")
        filters = horizontal()
        self.log_level = QComboBox()
        self.log_level.addItems(("Mọi mức", "INFO", "WARN", "ERROR"))
        self.log_level.setAccessibleName("Mức nhật ký")
        self.log_node = QComboBox()
        self.log_node.addItem("Mọi node")
        self.log_node.setAccessibleName("Node ghi nhật ký")
        self.log_time = QComboBox()
        self.log_time.addItems(("Mọi thời điểm", "15 phút qua", "60 phút qua", "Hôm nay"))
        self.log_time.setAccessibleName("Khoảng thời gian")
        for control in (self.log_level, self.log_node, self.log_time):
            control.currentIndexChanged.connect(self._render_logs)
            filters.addWidget(control, 1)
        filters.addWidget(button("Xuất CSV", self._export_logs))
        inner.addLayout(filters)
        self.log_count = label("", "tiny")
        inner.addWidget(self.log_count)
        layout.addWidget(box)
        self.log_table = make_table(LOG_HEADERS, (140, 58, 135, 105, 265, 140, 70, 70, 180), 420)
        layout.addWidget(self.log_table, 1)

    def _settings(self):
        if self.live:
            self._live_settings()
            return
        layout = self._page(7)
        bluetooth, bt_layout = panel("Bluetooth SPP/RFCOMM")
        bt_layout.addWidget(label(
            "Thiết bị cấu hình: orangepi4pro · UUID 00001101-0000-1000-8000-00805f9b34fb",
            "tiny", wrap=True,
        ))
        bt_row = horizontal()
        bt_row.addWidget(label("Cổng COM", "sectionLabel"))
        self.port_select = QComboBox()
        self.port_select.setEditable(True)
        self.port_select.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.port_select.addItems(("COM6", "COM3", "COM4", "COM5", "COM7", "COM8", "COM9"))
        self.port_select.setAccessibleName("Cổng COM DEMO")
        self.port_select.lineEdit().setMaxLength(8)
        bt_row.addWidget(self.port_select)
        bt_row.addWidget(button("Áp dụng cổng DEMO", self._set_port))
        bt_row.addStretch()
        self.link_toggle = button("Ngắt liên kết DEMO", self._toggle_link)
        bt_row.addWidget(self.link_toggle)
        self.ping_button = button("PING", lambda: self._send("PING"))
        bt_row.addWidget(self.ping_button)
        bt_layout.addLayout(bt_row)
        bt_layout.addWidget(label("Bản DEMO mô phỏng liên kết. Cổng đã chọn chỉ dùng để hiển thị.", "tiny", wrap=True))
        layout.addWidget(bluetooth)

        mode, mode_layout = panel("Chế độ vận hành")
        self.mode_details = label("", "detailValue")
        mode_layout.addWidget(self.mode_details)
        mode_layout.addWidget(label(
            "AUTO tự chạy khi sẵn sàng và sau RESET. MANUAL dùng START để bắt đầu hoặc tiếp tục nhiệm vụ.",
            "tiny", wrap=True,
        ))
        mode_row = horizontal()
        self.mode_select = QComboBox()
        self.mode_select.addItems(("MANUAL", "AUTO"))
        self.mode_select.setAccessibleName("Chọn chế độ vận hành DEMO")
        self.mode_dirty = False
        self.mode_select.activated.connect(self._mark_mode_dirty)
        mode_row.addWidget(self.mode_select)
        self.save_mode = button("Lưu chế độ DEMO", self._save_mode)
        mode_row.addWidget(self.save_mode)
        mode_row.addStretch()
        mode_layout.addLayout(mode_row)
        layout.addWidget(mode)

        scenario, scenario_layout = panel("Kịch bản DEMO")
        scenario_layout.addWidget(label("Đổi kịch bản để thử tổng mục tiêu khác nhau.", "tiny", wrap=True))
        scenario_row = horizontal()
        self.scenario = QComboBox()
        for key, name in SCENARIOS.items():
            self.scenario.addItem(str(name), key)
        self.scenario.setAccessibleName("Kịch bản khảo sát DEMO")
        scenario_row.addWidget(self.scenario)
        self.apply_scenario = button("Nạp kịch bản", self._set_scenario)
        scenario_row.addWidget(self.apply_scenario)
        scenario_row.addStretch()
        scenario_layout.addLayout(scenario_row)
        self.fault_toggle = QCheckBox("Mô phỏng lỗi LiDAR")
        self.fault_toggle.toggled.connect(self._simulate_fault)
        scenario_layout.addWidget(self.fault_toggle)
        layout.addWidget(scenario)
        layout.addStretch()



    def _live_settings(self):
        layout = self._page(7)
        panel_widget, settings = panel("Bluetooth SPP/RFCOMM")
        settings.addWidget(label("Chọn cổng COM đi ra của thiết bị orangepi4pro.", "muted", wrap=True))
        controls = horizontal()
        controls.addWidget(label("Cổng COM", "sectionLabel"))
        self.port_select = QComboBox()
        self.port_select.setEditable(True)
        self.port_select.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.port_select.setAccessibleName("Cổng COM Bluetooth")
        self.port_select.lineEdit().setMaxLength(8)
        controls.addWidget(self.port_select)
        controls.addWidget(button("Làm mới cổng", self._refresh_ports))
        self.apply_port = button("Áp dụng cổng", self._set_port)
        controls.addWidget(self.apply_port)
        controls.addStretch()
        self.link_toggle = button("Kết nối", self._toggle_link)
        self.ping_button = button("PING", lambda: self._send("PING"))
        controls.addWidget(self.link_toggle)
        controls.addWidget(self.ping_button)
        settings.addLayout(controls)
        self.live_status = label("", "detailValue", wrap=True)
        self.live_status.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        settings.addWidget(self.live_status)
        layout.addWidget(panel_widget)
        status_widget, status_layout = panel("Dữ liệu nhận từ Orange Pi")
        status_grid = QGridLayout()
        status_grid.setColumnStretch(1, 1)
        status_grid.setHorizontalSpacing(14)
        self.live_ping = row_label(status_grid, 0, "PING/PONG")
        self.live_gateway = row_label(status_grid, 1, "Gateway SPP")
        self.live_ros = row_label(status_grid, 2, "Trạng thái ROS 2")
        status_layout.addLayout(status_grid)
        layout.addWidget(status_widget)
        layout.addStretch()
        self.port_select.setEditText(self.port)
        self._refresh_ports()

    def _refresh_ports(self):
        selected = self.port_select.currentText() or self.port
        self.port_select.clear()
        self.port_select.addItems(list(dict.fromkeys((self.port, *self.backend.available_ports()))))
        self.port_select.setEditText(selected)

    def closeEvent(self, event):
        if self.live:
            self.backend.close()
        super().closeEvent(event)

    def _navigate(self, index):
        self.nav_buttons[index].setChecked(True)
        self.pages.setCurrentWidget(self.route_pages[index])

    def _tick(self):
        current = monotonic()
        self.backend.advance(current - self.last_tick)
        self.last_tick = current
        self.refresh()

    def refresh(self):
        incoming = self.backend.snapshot()
        self.latest_snapshot = incoming
        if self.live:
            self._refresh_live_link(incoming)
            self._render_page()
            return
        connected = incoming.get("connected", False)
        if connected or not self.snapshot:
            self.snapshot = incoming
        if connected:
            self.last_seen = datetime.now()
        set_badge(self.link_badge, "●  Bluetooth DEMO" if connected else "●  Bluetooth ngắt",
                  "good" if connected else "bad")
        set_badge(self.port_badge, self.port)
        if connected and incoming.get("readiness") == "RESETTING":
            set_badge(self.ros_badge, "ROS 2 đang khởi tạo", "info")
        elif connected:
            ros_ok = incoming.get("ros_connected", False)
            set_badge(self.ros_badge, "ROS 2 giả lập" if ros_ok else "ROS 2 chưa kết nối",
                      "info" if ros_ok else "bad")
        else:
            set_badge(self.ros_badge, "ROS 2 · dữ liệu cũ", "warn")
        set_badge(self.mode_badge, text_or(self.snapshot.get("mode")) + (" · cũ" if not connected else ""))
        self.stale.setVisible(not connected)
        if not connected:
            time = self.last_seen.strftime("%H:%M:%S") if self.last_seen else UNKNOWN
            self.stale_text.setText(f"Mất liên kết DEMO · Dữ liệu cuối lúc {time}.")
        if connected:
            self._check_pending(incoming.get("logs", ()))
        self._render_page()

    def _refresh_live_link(self, data):
        self.snapshot = data
        state = data.get("link_state")
        detail = text_or(data.get("link_detail"), "Chưa mở cổng Bluetooth.")
        bluetooth, tone = {
            "CONNECTING": ("●  Đang kết nối", "info"),
            "WAITING": ("●  Cổng mở · chờ Pi", "warn"),
            "STALE": ("●  Cổng mở · dữ liệu cũ", "warn"),
            "SPP": ("●  SPP đã xác minh", "good"),
            "ONLINE": ("●  Gateway đã kết nối", "good"),
            "ERROR": ("●  Lỗi Bluetooth", "bad"),
        }.get(state, ("●  Bluetooth ngắt", "warn"))
        set_badge(self.link_badge, bluetooth, tone)
        self.link_badge.setToolTip(detail)
        set_badge(self.port_badge, self.port)
        stale = data.get("snapshot_received") and data.get("snapshot_stale")
        ros_ready = bool(data.get("ros_connected"))
        if stale:
            set_badge(self.ros_badge, "ROS 2 · dữ liệu cũ", "warn")
        elif ros_ready:
            set_badge(self.ros_badge, "ROS 2 · có dữ liệu", "good")
        else:
            set_badge(self.ros_badge, "ROS 2 · chưa có dữ liệu")
        self.stale.setVisible(bool(stale))
        self.stale_text.setText("Dữ liệu robot đã cũ. Chờ gateway gửi trạng thái mới.")
        active = bool(data.get("link_open") or state == "CONNECTING")
        ping_ready = bool(data.get("link_open") and not data.get("ping_pending"))
        action = "Ngắt kết nối" if active else f"Kết nối {self.port}"
        self.quick_link.setText(action)
        self.quick_ping.setEnabled(ping_ready)
        self.link_toggle.setText(action)
        self.ping_button.setEnabled(ping_ready)
        self.apply_port.setEnabled(not active)
        self.port_select.setEnabled(not active)
        ping_ms = data.get("ping_ms")
        ping_info = "Chưa có phản hồi"
        if data.get("ping_pending"):
            ping_info = "Đang chờ PONG"
        elif data.get("ping_error"):
            ping_info = data["ping_error"]
        elif data.get("connected") and isinstance(ping_ms, (float, int)):
            ping_info = f"PONG · {ping_ms:.1f} ms"
        self.live_ping.setText(ping_info)

        control = data.get("control") or {}
        gateway = state == "ONLINE" or (state == "SPP" and bool(control.get("task_session_id")))
        if gateway:
            self.live_gateway.setText("Đã nhận thông tin từ Gateway")
        else:
            self.live_gateway.setText("Chưa nhận bắt tay")
        age = data.get("snapshot_age_seconds")
        if stale and isinstance(age, (float, int)):
            source = f"Dữ liệu cũ · gói cuối cách đây {age:.1f} s"
        elif ros_ready and isinstance(age, (float, int)):
            source = f"Đang nhận dữ liệu · gói cuối cách đây {age:.1f} s"
        elif gateway and data.get("snapshot_received"):
            source = "Gateway đã gửi trạng thái · đang chờ dữ liệu từ các node ROS 2"
        else:
            source = "Chưa có dữ liệu ROS 2"
        self.live_ros.setText(source)
        self.live_status.setText(detail)
        if state != self.last_link_state and state in {"ERROR", "WAITING", "STALE", "SPP", "ONLINE"}:
            self._notice(detail, state in {"SPP", "ONLINE"})
        self.last_link_state = state
        ping = data.get("ping_result") or {}
        request_id = ping.get("request_id")
        if request_id in self.pending:
            self.pending.pop(request_id)
            self._handle_ack(ping)
        reply = data.get("control_result") or {}
        request_id = reply.get("request_id")
        if request_id in self.pending:
            self.pending.pop(request_id)
            self._handle_ack(reply)
        self._render_live_controls(data)

    def _live_commands(self, data):
        control = data.get("control") or {}
        if (
            data.get("link_state") not in {"SPP", "ONLINE"} or data.get("control_stale")
            or not control.get("task_session_id")
        ):
            return ()
        return tuple(
            command for command in control.get("commands") or ()
            if command != "START" or control.get("boot_mode") == "APP"
        )

    def _render_live_controls(self, data):
        control = data.get("control") or {}
        mode = control.get("boot_mode") if not data.get("control_stale") else None
        link_ready = data.get("link_state") in {"SPP", "ONLINE"}
        if not link_ready:
            mode = None
        status, tone = {
            "WAITING": ("Chờ kết nối app", "warn"),
            "APP": ("Có app giám sát", "good"),
            "FALLBACK": ("Tự chạy dự phòng", "info"),
        }.get(mode, ("Chờ xác nhận chế độ", ""))
        remaining = control.get("remaining_s")
        if mode == "WAITING" and isinstance(remaining, (float, int)) and math.isfinite(remaining):
            seconds = max(0, min(120, math.ceil(remaining)))
            minutes, seconds = divmod(seconds, 60)
            status += f" · {minutes}:{seconds:02d}"
        set_badge(self.boot_badge, status, tone)
        active = self._live_commands(data)
        start_reason = self._start_unavailable_reason(data, control, mode, link_ready)
        blocker = control.get("start_blocker") if mode == "APP" else None
        start_confirmation = "START" in active and control.get("start_empty_confirmation_required")
        note = "START · Xác nhận bàn nâng trống" if start_confirmation else ""
        self.start_note.setText(note if "START" in active else start_reason)
        self.start_note.setToolTip(note or blocker or start_reason)
        tips = {
            "START": "Bắt đầu phiên nhiệm vụ khi Pi xác nhận đã sẵn sàng.",
            "STOP": "Gửi yêu cầu dừng robot ngay qua Bluetooth.",
            "RESET": "Tạo phiên nhiệm vụ mới khi robot ở HOME.",
        }
        for command, action in self.control_buttons.items():
            action.setEnabled(command in active)
            action.setToolTip(tips[command] if command in active else "Pi chưa cho phép thao tác này.")
        start = self.control_buttons["START"]
        start.setVisible(mode != "FALLBACK")
        if "START" not in active:
            start.setToolTip(blocker or start_reason)
        elif start_confirmation:
            start.setToolTip("Xác nhận robot ở HOME và bàn nâng trống trước khi Pi tự hạ.")

    @staticmethod
    def _start_unavailable_reason(data, control, mode, link_ready):
        if not link_ready:
            if data.get("link_open"):
                return "START · Chờ dữ liệu mới từ Pi"
            return "START · Chờ Bluetooth"
        if mode is None:
            return "START · Chờ trạng thái điều khiển từ Pi"
        if mode == "WAITING":
            return "START · Chờ xác nhận kết nối"
        if mode == "FALLBACK":
            return "Pi tự bắt đầu khi sẵn sàng"
        phase = control.get("phase")
        if phase == "RUNNING":
            return "Nhiệm vụ đang chạy"
        if phase in {"FAULT", "STOPPING", "RESETTING"}:
            return {
                "FAULT": "START · Pi đang báo lỗi",
                "STOPPING": "START · Đang xác minh dừng",
                "RESETTING": "START · Đang tạo phiên mới",
            }[phase]
        if not data.get("ros_connected"):
            return "START · Chờ dữ liệu ROS 2"
        return "START · Chờ robot sẵn sàng"

    def _render_page(self):
        if not self.snapshot:
            return
        page = self.pages.currentWidget().property("route")
        data = self.snapshot
        if page == 0:
            self._render_overview(data)
        elif page == 1:
            self.full_map.set_snapshot(data)
        elif page == 2:
            self._render_mission(data)
        elif page == 3:
            self._render_slots(self.warehouse_slots, data)
            if self.live:
                self.warehouse_map.set_snapshot(data)
        elif page == 4:
            self._render_nodes(data)
        elif page == 5:
            fill_table(self.sensor_table, data.get("telemetry", {}).items())
        elif page == 6:
            self._render_logs()
        elif page == 7 and not self.live:
            self._render_settings(data)

    def _render_overview(self, data):
        connected = bool(self.latest_snapshot.get("connected"))
        readiness = data.get("readiness")
        start = data.get("start") or {}
        paused = readiness == "STOPPED" and start.get("resumes_mission")
        control = data.get("control") or {}
        phase = control.get("phase") if self.live and connected and not data.get("control_stale") else None
        state, tone = READINESS.get(readiness, (UNKNOWN, ""))
        if self.live and data.get("snapshot_stale"):
            state, tone = "Dữ liệu cũ", "warn"
        elif not connected:
            state, tone = ("Chờ dữ liệu từ Pi" if self.live and data.get("link_open") else "Chưa kết nối"), "warn"
        elif paused:
            state = "Tạm dừng"
        if phase in LIVE_PHASES:
            state, tone = LIVE_PHASES[phase]
            paused = phase in {"PAUSED", "STOPPED"}
        mission = data.get("mission") or {}
        total = mission.get("total")
        temporary = mission.get("survey_detected")
        if mission.get("surveying"):
            survey = text_or(temporary, UNKNOWN)
            survey_detail = "Tạm thời · đang khảo sát" if readiness == "RUNNING" else "Tạm thời · khảo sát tạm dừng"
        elif total is None:
            survey = UNKNOWN
            survey_detail = "Chờ khảo sát"
        else:
            survey = str(total)
            survey_detail = f"Hàng A {text_or(mission.get('count_a'))}  /  Hàng B {text_or(mission.get('count_b'))}"
        cargo = data.get("cargo")
        lift = text_or(data.get("lift"), UNKNOWN)
        if paused and lift in {"Đang nâng", "Đang hạ"}:
            lift = lift.replace("Đang", "Tạm dừng", 1)
        if self.live:
            readiness_detail = data.get("reason") if data.get("ros_connected") else data.get("link_detail")
            if phase in {"STOPPING", "FAULT"} and control.get("stop_verified") is not True:
                readiness_detail = "Chưa xác minh robot đã dừng"
                if control.get("error"):
                    readiness_detail += f" · {control['error']}"
            elif control.get("error") and phase:
                readiness_detail = control["error"]
            elif phase in {"PAUSED", "STOPPED"} and control.get("stop_verified") is True:
                readiness_detail = "Pi đã xác nhận robot dừng"
            if data.get("carrying") is True:
                cargo_detail = f"Đang mang {cargo}" if cargo else "Đang mang hàng"
            elif data.get("carrying") is False:
                cargo_detail = "Không mang hàng"
            else:
                cargo_detail = "Chưa có dữ liệu tải"
        else:
            readiness_detail = data.get("reason") if connected else "Liên kết Bluetooth DEMO đã ngắt."
            cargo_detail = f"Đang mang {cargo}" if cargo else "Không mang pallet trong DEMO"
        values = (
            (state, readiness_detail),
            (self._progress_text(mission),
             f"Còn lại {mission['remaining']}" if mission.get("remaining") is not None else "Chờ chốt danh sách"),
            (survey, survey_detail),
            (lift, cargo_detail),
        )
        state_color = {"good": "#70edca", "info": "#9ecbff", "warn": "#ffd69a", "bad": "#ffacae"}.get(tone, "#f1f6ff")
        if tone != self.metric_tone:
            self.metric_tone = tone
            self.metrics[0][0].setStyleSheet(f"color: {state_color};")
        for (output, description), (value, detail) in zip(self.metrics, values):
            output.setText(value)
            description.setText(text_or(detail))
            if self.live:
                description.setToolTip(text_or(detail, ""))
        if not self.live:
            self._render_demo_actions(data, connected)
        self._render_survey_pallets(mission, data.get("pallets", ()))
        self.mini_map.set_snapshot(data)
        self._set_mission_details(self.overview_mission, mission, readiness, paused=paused)
        self._render_slots(self.mini_slots, data)

        if self.live:
            self._render_overview_nodes(data)
            return
        nodes = data.get("nodes", ())
        affected = [node for node in nodes if node.get("error")]
        count = len(affected)
        if readiness == "RESETTING":
            set_badge(self.mini_node_summary, f"{len(nodes)} node đang khởi tạo", "info")
        else:
            set_badge(self.mini_node_summary, f"{count} / {len(nodes)} có cảnh báo" if count else f"{len(nodes)} thành phần",
                      "warn" if count else "good")
        preview = affected + [node for node in nodes if not node.get("error")]
        for index, ui in enumerate(self.mini_nodes):
            node = preview[index] if index < len(preview) else {}
            name = node.get("label") or node.get("name")
            ui.setText(f"{name} · {text_or(node.get('state'))}" if name else "—")

        logs = self._sorted_logs()[:3]
        for index, ui in enumerate(self.mini_logs):
            if index >= len(logs):
                ui.setText("—")
                continue
            entry = logs[index]
            time = text_or(entry.get("time")).split("T")[-1]
            ui.setText(f"{time}  {entry.get('level', '')} · {text_or(entry.get('message'))}")

    def _render_overview_nodes(self, data):
        nodes = sorted(data.get("nodes") or (), key=lambda node: (
            not bool(node.get("error")), node.get("name") or node.get("id") or "",
        ))
        failures = sum(bool(node.get("error")) for node in nodes)
        if not nodes:
            summary = "Chờ dữ liệu ROS 2"
        else:
            summary = f"{len(nodes)} node được báo cáo"
            if failures:
                summary += f" · {failures} báo lỗi"
            if data.get("snapshot_stale"):
                summary += " · dữ liệu cũ"
        self.mini_node_summary.setText(summary)
        rows = []
        tones = []
        for node in nodes:
            state, failure = node.get("state"), node.get("error")
            rows.append((node.get("name") or node.get("label"), f"Lỗi · {failure}" if failure else state))
            tones.append(
                "ERROR" if failure else "GOOD" if state == "Có dữ liệu" else
                "INFO" if state == "Có trong ROS graph" else "WARN"
            )
        fill_table(self.overview_nodes, rows, tuple(node.get("id") for node in nodes),
                   tone_column=1, row_tones=tuple(tones))

    def _render_demo_actions(self, data, connected):
        start = data["start"]
        auto_mode = data.get("mode") == "AUTO"
        self.start_button.setVisible(not auto_mode)
        self.start_button.setEnabled(connected and not auto_mode and not start["blocked_reason"])
        if not connected:
            start_tip = "Kết nối lại liên kết DEMO để gửi START."
        elif start["blocked_reason"]:
            start_tip = start["blocked_reason"]
        elif start["resumes_mission"]:
            start_tip = "Tiếp tục nhiệm vụ tại vị trí và bước đã tạm dừng."
        else:
            start_tip = "Bắt đầu phiên DEMO mới."
        self.start_button.setToolTip(start_tip)
        self.stop_button.setEnabled(connected)
        self.reset_button.setEnabled(connected and data.get("readiness") != "RESETTING")
        reset_next = "tự chạy khi sẵn sàng" if auto_mode else "chờ START"
        self.reset_button.setToolTip(f"Khởi tạo lại toàn bộ phiên DEMO rồi {reset_next}.")

    def _render_survey_pallets(self, mission, pallets):
        if mission.get("total") is None:
            summary = "Chờ chốt kết quả khảo sát" if mission.get("surveying") else "Chờ khảo sát"
        elif not pallets:
            summary = "Không có pallet nguồn" if mission.get("total") == 0 else "Chưa có danh sách pallet"
        else:
            summary = "   |   ".join(f"{pallet['id']} · {cargo_type(pallet.get('kind'))}" for pallet in pallets)
        self.survey_pallets.setText(summary)

    @staticmethod
    def _progress_text(mission):
        total = mission.get("total")
        completed = mission.get("completed")
        return UNKNOWN if total is None or completed is None else f"{completed} / {total}"

    def _set_mission_details(self, details, mission, readiness, *, paused):
        name, stage, raw, fields, progress, caption = details
        name.setText(text_or(mission.get("name"), ""))
        name.setVisible(bool(name.text()))
        stage_name = text_or(mission.get("stage"), "Đang chờ")
        if paused:
            stage_name = f"{'Đã dừng' if self.live else 'Tạm dừng'} · {stage_name}"
        stage.setText(stage_name)
        raw.setText(f"State  {text_or(mission.get('state'))}")
        for key, cell in fields.items():
            value = mission.get(key)
            cell.setText(cargo_type(value) if key == "kind" else text_or(value, UNKNOWN))
        total = mission.get("total")
        done = mission.get("completed")
        if total is None or done is None:
            progress.setValue(0)
            if mission.get("surveying"):
                survey_state = "Đang khảo sát" if readiness == "RUNNING" else "Khảo sát tạm dừng"
                caption.setText(f"{survey_state} · chưa chốt tổng mục tiêu")
            else:
                caption.setText(UNKNOWN)
        else:
            percent = int(100 * done / total) if total else int(readiness == "COMPLETE") * 100
            progress.setValue(max(0, min(100, percent)))
            caption.setText(f"{done} / {total} pallet đã xác nhận cất hàng")

    def _render_mission(self, data):
        mission = data.get("mission") or {}
        readiness = data.get("readiness")
        paused = readiness == "STOPPED" and data.get("start", {}).get("resumes_mission")
        self._set_mission_details(self.mission_details, mission, readiness, paused=paused)
        if mission.get("surveying"):
            state = "Đang khảo sát" if readiness == "RUNNING" else "Khảo sát tạm dừng"
            self.pallet_caption.setText(
                f"{state} · phát hiện tạm thời {text_or(mission.get('survey_detected'), UNKNOWN)}."
            )
        elif mission.get("total") is None:
            self.pallet_caption.setText("Danh sách chính thức xuất hiện khi kết thúc khảo sát.")
        else:
            self.pallet_caption.setText(f"{mission['total']} mục tiêu hợp lệ trong phiên DEMO.")
        rows = []
        for pallet in data.get("pallets", ()):
            elapsed = pallet.get("elapsed")
            rows.append((
                pallet.get("id"), cargo_type(pallet.get("kind")), point_text(pallet.get("x"), pallet.get("y")),
                pallet.get("state"), "Có" if pallet.get("selected") else "—",
                "Có" if pallet.get("locked") else "—", pallet.get("destination"),
                f"{elapsed:.1f} s" if isinstance(elapsed, (int, float)) else elapsed,
                pallet.get("result"),
            ))
        fill_table(self.pallet_table, rows)

    def _render_slots(self, tiles, data):
        slots = {item["id"]: item for item in data.get("warehouse") or ()}
        frame = (data.get("warehouse_layout") or {}).get("frame")
        stale = bool(data.get("warehouse_stale") or data.get("snapshot_stale"))
        for slot_id, tile in tiles.items():
            tile.update_status(slots.get(slot_id, {}), live=self.live, frame=frame, stale=stale)

    def _render_nodes(self, data):
        nodes = data.get("nodes", ())
        ids = tuple(node["id"] for node in nodes)
        rows = (tuple(node.get(field) for field in NODE_FIELDS) for node in nodes)
        fill_table(self.node_table, rows, ids)
        self._node_selected()

    def _selected_node(self):
        current = self.node_table.item(self.node_table.currentRow(), 0)
        node_id = current.data(Qt.ItemDataRole.UserRole) if current else None
        return next((item for item in self.snapshot.get("nodes", ()) if item["id"] == node_id), {})

    def _node_selected(self):
        node = self._selected_node()
        if not node:
            self.node_summary.setText("Chọn một thành phần trong bảng.")
            self.node_diagnostics.clear()
        else:
            self.node_summary.setText(f"{node['name']} · {text_or(node.get('scope'))}")
            self.node_diagnostics.setText(f"Lỗi {text_or(node.get('error'))}   /   Khôi phục {text_or(node.get('recovery'))}")
        if not self.live:
            self.restart_button.setEnabled(bool(
                node.get("restartable") and self.latest_snapshot.get("connected")
                and node.get("state") != "Đang khôi phục" and self.snapshot.get("readiness") != "RESETTING"
            ))

    def _restart_selected(self):
        node = self._selected_node()
        if node:
            self._send("RESTART_NODE", node_id=node["id"])

    def _sorted_logs(self):
        return sorted(reversed(self.snapshot.get("logs", ())), key=lambda entry: entry.get("time", ""), reverse=True)

    def _filtered_logs(self):
        level = self.log_level.currentText() if self.log_level.currentIndex() else None
        node = self.log_node.currentText() if self.log_node.currentIndex() else None
        period = self.log_time.currentIndex()
        now = datetime.now()
        for entry in self._sorted_logs():
            if level and entry.get("level") != level:
                continue
            if node and entry.get("node") != node:
                continue
            if period:
                try:
                    stamp = datetime.fromisoformat(entry.get("time") or "")
                    current = now.astimezone() if stamp.tzinfo else now
                except ValueError:
                    continue
                if period in (1, 2) and not 0 <= (current - stamp).total_seconds() < (900 if period == 1 else 3600):
                    continue
                if period == 3 and stamp.astimezone().date() != now.date():
                    continue
            yield entry

    def _render_logs(self):
        node_names = sorted({line["node"] for line in self.snapshot.get("logs", ()) if line.get("node")})
        current = self.log_node.currentText()
        if node_names != [self.log_node.itemText(i) for i in range(1, self.log_node.count())]:
            self.log_node.blockSignals(True)
            self.log_node.clear()
            self.log_node.addItems(["Mọi node", *node_names])
            self.log_node.setCurrentIndex(max(0, self.log_node.findText(current)))
            self.log_node.blockSignals(False)
        rows = [tuple(entry.get(field) for field in LOG_FIELDS) for entry in self._filtered_logs()]
        self.log_count.setText(f"{len(rows)} sự kiện phù hợp")
        fill_table(self.log_table, rows, tone_column=1)

    def _export_logs(self):
        name = "amr-robot-log.csv" if self.live else "amr-demo-log.csv"
        path, _filter = QFileDialog.getSaveFileName(self, "Xuất nhật ký AMR", name, "CSV (*.csv)")
        if path:
            self.export_logs(path)

    def export_logs(self, path):
        try:
            with open(path, "w", encoding="utf-8-sig", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(LOG_HEADERS)
                for entry in self._filtered_logs():
                    writer.writerow(entry.get(field) for field in LOG_FIELDS)
        except OSError as error:
            self._notice(f"Lỗi xuất nhật ký · {error}", False)
            return False
        self._notice(f"Đã xuất nhật ký · {path}", True)
        return True

    def _render_settings(self, data):
        connected = bool(self.latest_snapshot.get("connected"))
        mode = data.get("mode")
        self.mode_details.setText(f"Chế độ đã lưu trong DEMO · {text_or(mode)}" + ("" if connected else " · dữ liệu cũ"))
        if not self.mode_dirty and mode:
            self.mode_select.setCurrentText(mode)
        self.link_toggle.setText("Ngắt liên kết DEMO" if connected else "Kết nối lại DEMO")
        self.ping_button.setEnabled(connected)
        self.save_mode.setEnabled(connected)
        readiness = data.get("readiness")
        paused = data["start"]["resumes_mission"]
        self.apply_scenario.setEnabled(
            connected and readiness in {"READY", "STOPPED", "COMPLETE"}
            and not paused and not data["start"]["blocked_reason"]
        )
        self.apply_scenario.setToolTip("RESET để kết thúc phiên đang tạm dừng." if paused else "Nạp cảnh mô phỏng.")
        self.fault_toggle.setEnabled(connected and readiness != "RESETTING")
        lidar_fault = bool(data.get("lidar_fault"))
        if self.fault_toggle.isChecked() != lidar_fault:
            blocked = self.fault_toggle.blockSignals(True)
            self.fault_toggle.setChecked(lidar_fault)
            self.fault_toggle.blockSignals(blocked)

    def _set_port(self):
        port = self.port_select.currentText().strip().upper()
        if not re.fullmatch(r"COM[1-9][0-9]{0,4}", port):
            self._notice("Tên cổng chưa hợp lệ. Nhập COM và số cổng Windows.", False)
            return
        if self.live and not self.backend.set_port(port):
            self._notice("Hãy ngắt liên kết hiện tại trước khi đổi cổng COM.", False)
            return
        self.port = port
        self.port_select.setEditText(port)
        self._notice(f"Đã chọn {port}" if self.live else f"Đã chọn {port} cho DEMO", True)
        self.refresh()

    def _toggle_link(self):
        if self.live:
            active = self.latest_snapshot.get("link_open") or self.latest_snapshot.get("link_state") == "CONNECTING"
            if self.backend.set_connected(not active):
                if active:
                    self.pending.clear()
                message = "Đang đóng cổng Bluetooth." if active else f"Đang mở {self.port}."
                self._notice(message, True)
            else:
                self._notice("Cổng Bluetooth đang xử lý yêu cầu trước.", False)
            self.refresh()
            return
        connected = not self.latest_snapshot.get("connected")
        if connected:
            self.mode_dirty = False
        self.backend.set_connected(connected)
        self._notice("Đã đồng bộ trạng thái DEMO" if connected else "Đã ngắt liên kết DEMO", connected)
        self.refresh()

    def _mark_mode_dirty(self, _index):
        self.mode_dirty = True

    def _save_mode(self):
        self.mode_dirty = False
        self._send("SET_MODE", mode=self.mode_select.currentText())

    def _set_scenario(self):
        self._handle_ack(self.backend.set_scenario(self.scenario.currentData()))
        self.refresh()

    def _simulate_fault(self, enabled):
        self._handle_ack(self.backend.simulate_fault(enabled))
        self.refresh()

    def _send_live_control(self, command):
        data = self.backend.snapshot()
        if command not in self._live_commands(data):
            self._notice("Pi chưa cho phép thao tác này.", False)
            self.refresh()
            return
        session = data["control"]["task_session_id"]
        payload = {"task_session_id": session}
        if command == "START" and data["control"].get("start_empty_confirmation_required"):
            result = QMessageBox.question(
                self, "Xác nhận bàn nâng trống",
                "Xác nhận robot đang đứng ở HOME và bàn nâng không mang pallet. "
                "Sau START, Pi sẽ hạ bàn nâng về giới hạn dưới rồi tự khảo sát.\n\n"
                "Bạn xác nhận bắt đầu?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if result != QMessageBox.StandardButton.Yes:
                return
            current = self.backend.snapshot()
            if command not in self._live_commands(current) or current["control"]["task_session_id"] != session:
                self._notice("Trạng thái phiên đã thay đổi. Kiểm tra lại trước khi START.", False)
                self.refresh()
                return
            payload["empty_confirmed"] = True
        if command == "RESET":
            next_step = {
                "APP": "Phiên mới chờ bạn bấm START.",
                "FALLBACK": "Pi tự chạy khi phiên mới sẵn sàng.",
            }.get(data["control"].get("boot_mode"), "")
            result = QMessageBox.question(
                self, "Tạo phiên mới",
                "Xác nhận robot đã dừng an toàn và đặt đúng vị trí, đúng hướng tại HOME. "
                f"RESET sẽ làm mới bản đồ và nhiệm vụ. {next_step}\n\nBạn xác nhận tạo phiên mới?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if result != QMessageBox.StandardButton.Yes:
                return
            current = self.backend.snapshot()
            if command not in self._live_commands(current) or current["control"]["task_session_id"] != session:
                self._notice("Trạng thái phiên đã thay đổi. Kiểm tra lại trước khi RESET.", False)
                self.refresh()
                return
            payload["home_confirmed"] = True
        self._send(command, **payload)

    def _send(self, command, **payload):
        ack = self.backend.request(command, **payload)
        if ack.get("ok") and command in {"START", "STOP", "RESET"}:
            self.last_tick = monotonic()
        self._handle_ack(ack)
        self.refresh()
        return ack

    def _handle_ack(self, ack):
        ok = bool(ack.get("ok"))
        status = ack.get("status")
        command = ack.get("command", "Lệnh")
        request_id = ack.get("request_id", "—")
        if status == "ACCEPTED":
            self.pending[request_id] = command
            category = "ĐANG XỬ LÝ"
        elif status == "PONG":
            category = "PONG"
        else:
            category = "ACK" if ok else "ERROR"
        detail = ack.get("message", "") if self.live or status != "PONG" else ""
        profile = "SPP" if self.live else "DEMO"
        self._notice(f"{category} {profile} · {command} · {request_id}   {detail}".rstrip(), ok)

    def _check_pending(self, logs):
        if not self.pending:
            return
        terminal = {"DEMO_RESET_ACK", "DEMO_RESET_FAILED", "DEMO_RESTART_ACK", "DEMO_RESTART_FAILED"}
        for event in logs:
            request_id = event.get("request_id")
            if request_id not in self.pending or event.get("code") not in terminal:
                continue
            command = self.pending.pop(request_id)
            ok = bool(event.get("ok"))
            category = "ACK" if ok else "ERROR"
            self._notice(f"{category} DEMO · {command} · {request_id}   {event['message']}", ok)

    def _notice(self, message, success):
        self.receipt.setText(message)
        self.receipt.setToolTip(message)
        self.receipt.setStyleSheet(f"color: {'#8cead8' if success else '#ffb2b4'};")
        self.receipt.setVisible(bool(message))

