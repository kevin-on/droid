"""Local, read-only access to a running camera reader. See docs/camera_socket.md."""

import json
import os
import socket
import socketserver
import threading
from contextlib import suppress
from pathlib import Path

from droid.misc.time import time_ms


class CameraHandler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            while True:
                self.connection.settimeout(None)
                line = self.rfile.readline(4096)
                if not line.endswith(b"\n"):
                    return
                self.connection.settimeout(5)
                self._reply(line)
        except (ConnectionError, TimeoutError):
            return

    def _reply(self, line):
        try:
            header, image = self._request(json.loads(line))
        except Exception as error:
            # A failed capture is a complete response. A failed write ends the connection.
            header, image = {"error": str(error)}, None
        self.wfile.write(json.dumps(header).encode() + b"\n")
        if image is not None:
            self.wfile.write(memoryview(image).cast("B"))

    def _request(self, request):
        reader = self.server.reader
        op = request["op"]
        if op == "status":
            return reader.camera_status(), None
        if op == "camera_info":
            return {"cameras": reader.camera_info()}, None
        if op == "snapshot":
            requested_ms = time_ms()
            camera_id = request["camera_id"]
            after_ms = request.get("after_ms", requested_ms)
            if not isinstance(camera_id, str) or not camera_id:
                raise ValueError("Expected a camera_id")
            if type(after_ms) is not int or after_ms < 0:
                raise ValueError("after_ms must be a non-negative integer")
            image, stamps = reader.snapshot(camera_id, after_ms=after_ms)
            serial = camera_id.rsplit("_", 1)[0]
            return {
                "camera_id": camera_id,
                "requested_ms": requested_ms,
                "timestamp_ms": stamps[serial + "_frame_received"],
                "buffer_sequence": stamps["buffer_sequence"],
                "format": "BGR8",
                "shape": image.shape,
                "nbytes": image.nbytes,
            }, image
        raise ValueError(f"Unknown camera operation: {op}")


class CameraServer(socketserver.ThreadingUnixStreamServer):
    def __init__(self, path, reader):
        self.reader = reader
        self._clients = set()
        self.path = Path(path).expanduser().absolute()
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        super().__init__(str(self.path), CameraHandler)
        self._bound_path = self.path.stat()
        self.path.chmod(0o600)
        self._thread = threading.Thread(target=self.serve_forever, args=(0.05,), name="camera-socket", daemon=True)
        self._thread.start()

    def get_request(self):
        client, addr = super().get_request()
        self._clients.add(client)
        return client, addr

    def close_request(self, request):
        self._clients.discard(request)
        super().close_request(request)

    def close(self):
        self.shutdown()
        self._thread.join()
        # Wake handlers blocked on idle clients or on writing a large frame.
        for client in self._clients.copy():
            with suppress(OSError):
                client.shutdown(socket.SHUT_RDWR)
        self.server_close()
        with suppress(FileNotFoundError):
            if os.path.samestat(self.path.lstat(), self._bound_path):
                self.path.unlink()
