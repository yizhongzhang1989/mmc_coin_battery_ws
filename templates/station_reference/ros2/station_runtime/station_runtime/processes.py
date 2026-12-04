"""Ownership locks and port preflight for explicitly launched components."""

import fcntl
import hashlib
import os
import socket
import tempfile
from pathlib import Path


class ComponentLock:
    def __init__(self, identity):
        root = Path(tempfile.gettempdir()) / f"station-runtime-{os.getuid()}"
        root.mkdir(mode=0o700, exist_ok=True)
        if root.is_symlink() or root.stat().st_uid != os.getuid():
            raise RuntimeError("invalid component lock directory")
        path = root / (hashlib.sha256(identity.encode()).hexdigest() + ".lock")
        self.file = path.open("a+")
        try:
            fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.file.close()
            raise RuntimeError("component is already owned by another launch") from None

    def inherit(self):
        os.set_inheritable(self.file.fileno(), True)

    def close(self):
        self.file.close()


def require_available_port(host, port):
    with socket.socket() as probe:
        # Match the servers' restart semantics: TIME_WAIT is not a live listener.
        # SO_REUSEADDR still rejects an address held by a listening TCP socket.
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind((host, port))
        except OSError:
            raise RuntimeError(
                f"port {port} is already occupied; existing service left untouched"
            ) from None
