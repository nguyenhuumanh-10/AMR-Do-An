"""Temporary BlueZ SPP profile for the optional registration mode."""
from contextlib import ExitStack, contextmanager, suppress
import socket
from threading import Event, Thread

from .transport import serve_peer


BLUEZ_BUS = "org.bluez"
MANAGER_INTERFACE = "org.bluez.ProfileManager1"
PROFILE_INTERFACE = "org.bluez.Profile1"
DEVICE_INTERFACE = "org.bluez.Device1"
PROPERTIES_INTERFACE = "org.freedesktop.DBus.Properties"
PROFILE_PATH = "/org/amr/RobotBluetoothGateway"
SPP_UUID = "00001101-0000-1000-8000-00805f9b34fb"
PROFILE_NAME = "AMR Serial Port"


class _Client:
    """Own at most one accepted stream while BlueZ manages the listener."""

    def __init__(self, monitor, stop, logger, control):
        self._monitor = monitor
        self._stop = stop
        self._logger = logger
        self._control = control
        self._device = None
        self._connection = None
        self._closed = None
        self._worker = None
        self.failure = None

    def connect(self, device, fd, client_id=None):
        if self._stop.is_set() or (self._worker is not None and self._worker.is_alive()):
            raise RuntimeError("Gateway đã có kết nối hoặc đang dừng")
        descriptor = fd.take()
        try:
            connection = socket.socket(fileno=descriptor)
        except OSError:
            with suppress(OSError):
                socket.close(descriptor)
            raise

        closed = Event()
        worker = Thread(
            target=self._serve, args=(connection, closed, client_id), name="spp-client", daemon=True,
        )
        try:
            worker.start()
        except RuntimeError:
            connection.close()
            raise
        self._device = device
        self._connection = connection
        self._closed = closed
        self._worker = worker
        self._logger.info("Đã kết nối một máy khách RFCOMM qua BlueZ")

    def disconnect(self, device=None):
        if self._connection is None or (device is not None and self._device != device):
            return
        self._closed.set()
        with suppress(OSError):
            self._connection.shutdown(socket.SHUT_RDWR)
        self._connection.close()
        self._worker.join(timeout=1.0)

    def _serve(self, connection, closed, client_id):
        with connection:
            try:
                serve_peer(connection, self._monitor, closed, self._logger.warning, self._control, client_id)
            except OSError as error:
                if not closed.is_set():
                    self._logger.warning(f"Phiên RFCOMM đã kết thúc: {error}")
            except Exception as error:
                if not closed.is_set():
                    self.failure = error
                    self._stop.set()


@contextmanager
def open_bluez_profile(channel, monitor, stop, logger, control=None, control_device=None):
    """Register a paired-only profile and yield its GLib dispatch loop."""
    try:
        import dbus
        import dbus.service
        from dbus.mainloop.glib import DBusGMainLoop, threads_init
        from gi.repository import GLib
    except ImportError as error:
        raise RuntimeError("--register-spp cần python3-dbus và python3-gi trên Orange Pi") from error

    class Rejected(dbus.exceptions.DBusException):
        _dbus_error_name = "org.bluez.Error.Rejected"

    class Profile(dbus.service.Object):
        released = False

        def _check_sender(self, sender):
            if sender != owner:
                raise Rejected("Callback không đến từ BlueZ")

        def _client_id(self, device):
            if control is None or not control_device:
                return None
            try:
                properties = dbus.Interface(bus.get_object(owner, device, introspect=False),
                                            PROPERTIES_INTERFACE)
                details = properties.GetAll(DEVICE_INTERFACE, timeout=0.4)
            except dbus.exceptions.DBusException:
                return None
            address = details.get("Address")
            if details.get("Paired") and isinstance(address, str) and address.upper() == control_device:
                return control_device
            return None

        @dbus.service.method(PROFILE_INTERFACE, in_signature="", out_signature="", sender_keyword="sender")
        def Release(self, sender=None):
            self._check_sender(sender)
            self.released = True
            stop.set()
            client.disconnect()

        @dbus.service.method(PROFILE_INTERFACE, in_signature="oha{sv}", out_signature="", sender_keyword="sender")
        def NewConnection(self, device, fd, _properties, sender=None):
            self._check_sender(sender)
            try:
                client.connect(device, fd, self._client_id(device))
            except (OSError, RuntimeError, ValueError) as error:
                raise Rejected(str(error)) from error

        @dbus.service.method(PROFILE_INTERFACE, in_signature="o", out_signature="", sender_keyword="sender")
        def RequestDisconnection(self, device, sender=None):
            self._check_sender(sender)
            client.disconnect(device)

    threads_init()
    with ExitStack() as cleanup:
        try:
            bus = dbus.SystemBus(private=True, mainloop=DBusGMainLoop())
            cleanup.callback(bus.close)
            bus.set_exit_on_disconnect(False)
            bus.call_on_disconnection(lambda _connection: stop.set())
            owner = bus.get_name_owner(BLUEZ_BUS)
            manager = dbus.Interface(bus.get_object(owner, "/org/bluez", introspect=False), MANAGER_INTERFACE)
            client = _Client(monitor, stop, logger, control)
            profile_path = dbus.ObjectPath(PROFILE_PATH)
            profile = Profile(bus, profile_path)
            cleanup.callback(profile.remove_from_connection)
            manager.RegisterProfile(profile_path, SPP_UUID, dbus.Dictionary({
                "Name": PROFILE_NAME,
                "Role": "server",
                "Channel": dbus.UInt16(channel),
                "RequireAuthentication": dbus.Boolean(True),
            }, signature="sv"), timeout=5.0)
        except dbus.exceptions.DBusException as error:
            raise RuntimeError(f"Không đăng ký được SPP qua BlueZ ở kênh {channel}: {error}") from error

        def unregister():
            if not profile.released:
                try:
                    manager.UnregisterProfile(profile_path, timeout=2.0)
                except dbus.exceptions.DBusException as error:
                    logger.warning(f"Phiên BlueZ đã kết thúc: {error}")

        cleanup.callback(unregister)
        cleanup.callback(client.disconnect)

        def owner_changed(current_owner):
            if current_owner != owner:
                profile.released = True
                stop.set()

        watch = bus.watch_name_owner(BLUEZ_BUS, owner_changed)
        cleanup.callback(watch.cancel)
        loop = GLib.MainLoop()

        def check_stop():
            if stop.is_set():
                loop.quit()
            return True

        def listen():
            timer = GLib.timeout_add(100, check_stop)
            try:
                if not stop.is_set():
                    loop.run()
            finally:
                GLib.source_remove(timer)
            if client.failure is not None:
                raise RuntimeError("Không truyền được dữ liệu qua phiên RFCOMM") from client.failure

        yield listen
