"""Bounded local RPC to the AMR session supervisor."""
import json
from pathlib import Path
import socket
from time import monotonic


MAX_CONTROL_BYTES = 8192
CONTROL_COMMANDS = frozenset(("START", "STOP", "RESET"))


class SupervisorClient:
    def __init__(self, endpoint=None):
        self.endpoint = endpoint or Path.home() / ".ros" / "amr-control" / "control.sock"

    def __call__(self, op, data):
        packet = json.dumps({"op": op, "data": data}, separators=(",", ":"), allow_nan=False)
        budget = 0.75 if op == "request" else 0.25
        until = monotonic() + budget
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as channel:
                channel.settimeout(budget)
                channel.connect(str(self.endpoint))
                channel.settimeout(max(0.001, until - monotonic()))
                channel.sendall(packet.encode("utf-8") + b"\n")
                reply = bytearray()
                while monotonic() < until and len(reply) <= MAX_CONTROL_BYTES:
                    channel.settimeout(max(0.001, until - monotonic()))
                    block = channel.recv(min(4096, MAX_CONTROL_BYTES + 1 - len(reply)))
                    if not block:
                        break
                    reply.extend(block)
                    if b"\n" in block:
                        line, _, _ = reply.partition(b"\n")
                        value = json.loads(line)
                        return value if isinstance(value, dict) else None
        except (OSError, ValueError, RecursionError):
            return None
        return None
