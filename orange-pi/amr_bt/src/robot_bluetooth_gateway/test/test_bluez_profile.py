"""Exercise the optional BlueZ profile without system D-Bus or radio access."""
import json
import socket
import sys
from threading import Event, Thread
from types import ModuleType, SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from robot_bluetooth_gateway.bluez_profile import (
    BLUEZ_BUS,
    MANAGER_INTERFACE,
    PROFILE_NAME,
    PROFILE_PATH,
    SPP_UUID,
    open_bluez_profile,
)


class _BusError(Exception):
    pass


class _Monitor:
    def snapshot(self):
        return {"ros_connected": True, "mode": "AUTO"}

    def latest_map(self):
        return None


class _Stream:
    def __init__(self):
        self.incoming = [b"PING\n"]
        self.outgoing = bytearray()
        self.closed = Event()
        self.sent = Event()
        self.shutdown = Mock()

    def __enter__(self):
        return self

    def __exit__(self, *_details):
        self.close()

    def close(self):
        self.closed.set()

    def setblocking(self, _value):
        pass

    def recv(self, _size):
        return self.incoming.pop(0) if self.incoming else b""

    def send(self, pending):
        self.outgoing.extend(pending)
        if self.outgoing.count(b"\n") >= 4:
            self.sent.set()
        return len(pending)


def _available(readers, writers, _errors, timeout):
    stream = readers[0]
    if not stream.incoming and not writers:
        stream.closed.wait(timeout)
    return readers if stream.incoming or stream.closed.is_set() else [], writers, []

class _GLib:
    def __init__(self):
        self._timer = None
        self.started = Event()
        self.finished = Event()

    def MainLoop(self):
        return SimpleNamespace(run=self._run, quit=self.finished.set)

    def _run(self):
        self.started.set()
        while not self.finished.wait(0.01):
            self._timer()

    def timeout_add(self, _interval, callback):
        self._timer = callback
        return 1

    def source_remove(self, _timer):
        self._timer = None


class _Bindings:
    owner = ":1.42"

    def __init__(self):
        self.manager = Mock()
        self.bus = Mock()
        self.bus.get_name_owner.return_value = self.owner
        self.bus.get_object.return_value = self.manager
        self.glib = _GLib()
        self.profile = None
        bindings = self

        class ServiceObject:
            def __init__(self, _bus, path):
                bindings.profile = self
                self.path = path
                self.remove_from_connection = Mock()

        dbus = ModuleType("dbus")
        dbus.SystemBus = Mock(return_value=self.bus)
        dbus.Interface = Mock(side_effect=lambda proxy, _name: proxy)
        dbus.Boolean = bool
        dbus.UInt16 = int
        dbus.ObjectPath = str
        dbus.Dictionary = lambda values, **_kwargs: values
        dbus.exceptions = SimpleNamespace(DBusException=_BusError)
        dbus.service = ModuleType("dbus.service")
        dbus.service.Object = ServiceObject
        dbus.service.method = lambda *args, **kwargs: lambda function: function
        glib = ModuleType("dbus.mainloop.glib")
        glib.DBusGMainLoop = object
        glib.threads_init = Mock()
        gi = ModuleType("gi")
        gi.repository = ModuleType("gi.repository")
        gi.repository.GLib = self.glib
        self.modules = {
            "dbus": dbus,
            "dbus.service": dbus.service,
            "dbus.mainloop": ModuleType("dbus.mainloop"),
            "dbus.mainloop.glib": glib,
            "gi": gi,
            "gi.repository": gi.repository,
        }


class BlueZProfileTests(TestCase):
    def setUp(self):
        self.bindings = _Bindings()
        imports = patch.dict(sys.modules, self.bindings.modules)
        imports.start()
        self.addCleanup(imports.stop)
        self.stop = Event()
        self.logger = Mock()

    def test_registers_existing_spp_identity_and_cleans_up(self):
        with open_bluez_profile(9, _Monitor(), self.stop, self.logger):
            self.assertEqual(self.bindings.profile.path, PROFILE_PATH)
            self.bindings.bus.get_name_owner.assert_called_once_with(BLUEZ_BUS)
            self.bindings.modules["dbus"].Interface.assert_called_once_with(
                self.bindings.manager, MANAGER_INTERFACE,
            )
            self.bindings.manager.RegisterProfile.assert_called_once_with(
                PROFILE_PATH, SPP_UUID, {
                    "Name": PROFILE_NAME,
                    "Role": "server",
                    "Channel": 9,
                    "RequireAuthentication": True,
                }, timeout=5.0,
            )
        self.bindings.manager.UnregisterProfile.assert_called_once_with(PROFILE_PATH, timeout=2.0)
        self.bindings.profile.remove_from_connection.assert_called_once_with()
        self.bindings.bus.close.assert_called_once_with()

    def test_accepts_one_bluez_fd_and_serves_read_only_packets(self):
        monitor = _Monitor()
        first = _Stream()
        second = _Stream()
        with (
            patch("robot_bluetooth_gateway.bluez_profile.socket.socket", side_effect=[first, second]) as opening,
            patch("robot_bluetooth_gateway.transport.select", side_effect=_available),
            open_bluez_profile(9, monitor, self.stop, self.logger),
        ):
            profile = self.bindings.profile
            owner = self.bindings.owner
            device = "/org/bluez/hci0/dev_00_11_22_33_44_55"
            fd = Mock()
            with self.assertRaises(_BusError):
                profile.NewConnection(device, fd, {}, sender=":1.99")
            fd.take.assert_not_called()

            fd.take.return_value = 17
            profile.NewConnection(device, fd, {}, sender=owner)
            opening.assert_called_once_with(fileno=17)
            duplicate = Mock()
            with self.assertRaises(_BusError):
                profile.NewConnection(device, duplicate, {}, sender=owner)
            duplicate.take.assert_not_called()

            self.assertTrue(first.sent.wait(timeout=1.0))
            frames = {}
            lines = first.outgoing.splitlines()
            self.assertIn(b"PONG", lines)
            for line in lines:
                if line != b"PONG":
                    packet = json.loads(line)
                    frames[packet["type"]] = packet["data"]
            self.assertEqual(frames["HELLO"], {"read_only": True})
            self.assertEqual(frames["SNAPSHOT"]["mode"], "AUTO")
            profile.RequestDisconnection("/org/bluez/hci0/dev_other", sender=owner)
            self.assertFalse(first.closed.is_set())
            profile.RequestDisconnection(device, sender=owner)
            self.assertTrue(first.closed.is_set())
            first.shutdown.assert_called_once_with(socket.SHUT_RDWR)

            fd.take.return_value = 18
            profile.NewConnection(device, fd, {}, sender=owner)
            profile.Release(sender=owner)
            self.assertTrue(second.closed.is_set())
            self.assertTrue(self.stop.is_set())

        self.bindings.manager.UnregisterProfile.assert_not_called()

    def test_quits_profiles_loop_when_stopped(self):
        with open_bluez_profile(9, _Monitor(), self.stop, self.logger) as listen:
            worker = Thread(target=listen, daemon=True)
            worker.start()
            self.assertTrue(self.bindings.glib.started.wait(timeout=1.0))
            self.stop.set()
            worker.join(timeout=1.0)
            self.assertFalse(worker.is_alive())

    def test_control_identity_comes_from_the_active_paired_device(self):
        control = Mock()
        fd = Mock()
        matching = "00:11:22:33:44:55"
        device = "/org/bluez/hci0/dev_00_11_22_33_44_55"
        with (
            patch("robot_bluetooth_gateway.bluez_profile._Client.connect") as connect,
            open_bluez_profile(9, _Monitor(), self.stop, self.logger, control, matching),
        ):
            profile = self.bindings.profile
            self.bindings.manager.GetAll.return_value = {"Paired": False, "Address": matching}
            profile.NewConnection(device, fd, {}, sender=self.bindings.owner)
            connect.assert_called_with(device, fd, None)
            self.bindings.manager.GetAll.return_value = {"Paired": True, "Address": "11:22:33:44:55:66"}
            profile.NewConnection(device, fd, {}, sender=self.bindings.owner)
            connect.assert_called_with(device, fd, None)
            self.bindings.manager.GetAll.return_value = {"Paired": True, "Address": matching}
            profile.NewConnection(device, fd, {}, sender=self.bindings.owner)
            connect.assert_called_with(device, fd, matching)

    def test_failed_registration_releases_export_and_bus(self):
        self.bindings.manager.RegisterProfile.side_effect = _BusError("Kênh đã được dùng")
        with self.assertRaisesRegex(RuntimeError, "Không đăng ký được SPP"):
            with open_bluez_profile(9, _Monitor(), self.stop, self.logger):
                self.fail("registration returned successfully")
        self.bindings.manager.UnregisterProfile.assert_not_called()
        self.bindings.profile.remove_from_connection.assert_called_once_with()
        self.bindings.bus.close.assert_called_once_with()

