import argparse
import sys

from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication

from .styles import STYLESHEET
from .ui import APP_NAME, ControlCenter


def main():
    parser = argparse.ArgumentParser(description=APP_NAME)
    parser.add_argument("--robot", action="store_true", help="Connect to the robot over Bluetooth")
    parser.add_argument("--port", default="COM6", help="Initial Bluetooth SPP port")
    args, qt_args = parser.parse_known_args()
    app = QApplication([sys.argv[0], *qt_args])
    app.setApplicationName(APP_NAME)
    app.setOrganizationName(APP_NAME)
    app.setStyle("Fusion")
    app.setFont(QFont("Segoe UI", 10))
    app.setStyleSheet(STYLESHEET)
    window = ControlCenter(live=args.robot, port=args.port)
    window.show()
    if args.robot:
        window.backend.set_connected(True, retry=True)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
