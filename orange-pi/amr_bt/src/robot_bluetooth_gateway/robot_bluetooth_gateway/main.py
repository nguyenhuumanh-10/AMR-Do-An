"""ROS 2 entry point for the AMR Bluetooth gateway."""
import argparse
from contextlib import ExitStack
from functools import partial
import os
import re
import sys
from threading import Event, Thread

from .control import SupervisorClient
from .transport import open_rfcomm_listener, serve_listener


def _channel(value):
    try:
        channel = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("Kênh phải là số nguyên từ 1 đến 30") from error
    if not 1 <= channel <= 30:
        raise argparse.ArgumentTypeError("Kênh phải là số nguyên từ 1 đến 30")
    return channel


def _control_address(value):
    value = value.upper()
    if not re.fullmatch(r"(?:[0-9A-F]{2}:){5}[0-9A-F]{2}", value):
        raise argparse.ArgumentTypeError("Địa chỉ Bluetooth phải có dạng XX:XX:XX:XX:XX:XX")
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description="Gateway SPP theo dõi và điều khiển nhiệm vụ AMR")
    parser.add_argument("--channel", type=_channel, required=True, help="kênh RFCOMM của SPP đã xác minh")
    parser.add_argument("--register-spp", action="store_true", help="tạm đăng ký dịch vụ SPP qua BlueZ")
    parser.add_argument("--control-device", type=_control_address,
                        default=os.environ.get("AMR_CONTROL_BT_ADDRESS") or None,
                        help="địa chỉ Bluetooth của máy Windows được điều khiển qua BlueZ")
    options, ros_args = parser.parse_known_args(argv)

    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

    from .ros_adapter import RosMonitor

    rclpy.init(args=[sys.argv[0], *ros_args])
    monitor = None
    executor = None
    stop = Event()
    errors = []
    try:
        monitor = RosMonitor()
        executor = SingleThreadedExecutor()
        executor.add_node(monitor)
        logger = monitor.get_logger()
        control = SupervisorClient()
        with ExitStack() as listeners:
            try:
                if options.register_spp:
                    from .bluez_profile import open_bluez_profile

                    listen = listeners.enter_context(open_bluez_profile(
                        options.channel, monitor, stop, logger, control, options.control_device,
                    ))
                else:
                    listener = listeners.enter_context(open_rfcomm_listener(options.channel))
                    listen = partial(serve_listener, listener, monitor, stop, logger, control)
            except (OSError, RuntimeError) as error:
                logger.error(f"Không mở được kênh RFCOMM {options.channel}: {error}")
                return 1

            def run_listener():
                try:
                    listen()
                except Exception as error:
                    errors.append(error)
                    stop.set()

            worker = Thread(target=run_listener, name="spp-telemetry", daemon=True)
            worker.start()
            control_info = "có cấu hình máy điều khiển" if options.register_spp and options.control_device else "chỉ đọc"
            logger.info(f"Gateway {control_info} đang nghe kênh RFCOMM {options.channel}")
            try:
                while rclpy.ok() and not stop.is_set():
                    executor.spin_once(timeout_sec=0.2)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                stop.set()
                worker.join(timeout=2.0)
            if errors:
                logger.error(f"Gateway RFCOMM gặp lỗi: {errors[0]}")
                return 1
        return 0
    finally:
        if executor is not None:
            executor.shutdown()
        if monitor is not None:
            monitor.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
