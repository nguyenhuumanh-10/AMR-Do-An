import math
import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QRectF
from PySide6.QtGui import QImage, QPainter, QPolygonF
from PySide6.QtWidgets import QApplication

from amr_control_center.map_view import BLUE, _MapCanvas, _warehouse_geometry


class RecordingCanvas(_MapCanvas):
    def __init__(self, **options):
        super().__init__(compact=True, **options)
        self.labels = {}

    def _paint_label(self, painter, label, text, color):
        self.labels[text] = QRectF(label)
        super()._paint_label(painter, label, text, color)


def warehouse_snapshot(yaw=math.pi / 2):
    return {
        "warehouse_layout": {"frame": "map", "verified": True},
        "warehouse": [
            {
                "id": name,
                "x": x,
                "y": y,
                "yaw": yaw,
                "width_m": 0.46,
                "depth_m": 0.30,
                "survey_confirmed": True,
                "physical": "empty",
                "selected": name == "A11",
            }
            for name, x, y in (
                ("A11", 0.55, 1.19),
                ("A21", 0.55, 0.81),
                ("B11", 1.21, 1.19),
                ("B21", 1.21, 0.81),
            )
        ],
        "pose": (0.55, 1.19, math.pi / 2),
    }


class WarehouseLabelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_both_views_put_all_slot_names_outside_footprints(self):
        for options in ({"live": True}, {"warehouse_only": True}):
            with self.subTest(options=options):
                canvas = RecordingCanvas(**options)
                canvas.resize(256, 205)
                snapshot = warehouse_snapshot()
                canvas.set_snapshot(snapshot)
                rendered = canvas.grab()
                self.assertFalse(rendered.isNull())
                center, scale = canvas._transform()
                footprints = {
                    slot["id"]: QPolygonF([
                        canvas._to_screen(p, center, scale) for p in _warehouse_geometry(slot)
                    ]).boundingRect()
                    for slot in snapshot["warehouse"]
                }
                labels = [canvas.labels[name] for name in footprints]
                for name, bounds in footprints.items():
                    label = canvas.labels[name]
                    if name.startswith("A"):
                        self.assertLess(label.right(), bounds.left())
                    else:
                        self.assertGreater(label.left(), bounds.right())
                    self.assertTrue(QRectF(canvas.rect()).contains(label))
                    self.assertFalse(any(label.intersects(box) for box in footprints.values()))
                self.assertFalse(any(
                    label.intersects(other)
                    for i, label in enumerate(labels)
                    for other in labels[i + 1:]
                ))

    def test_label_uses_visible_side_at_left_edge(self):
        canvas = RecordingCanvas(warehouse_only=True)
        canvas.resize(256, 205)
        target = QImage(256, 205, QImage.Format.Format_ARGB32)
        bounds = QRectF(4, 65, 46, 34)
        painter = QPainter(target)
        try:
            canvas._draw_slot_labels(painter, None, [(bounds, "A11", BLUE)])
        finally:
            painter.end()
        self.assertGreater(canvas.labels["A11"].left(), bounds.right())


if __name__ == "__main__":
    unittest.main()

