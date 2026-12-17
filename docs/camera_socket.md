# Local camera socket

Set `DROID_CAMERA_SOCKET` in the WS process that opens the cameras. Give each
robot a different path in a private directory. All clients of that robot use
the same path. Leave the variable unset to disable the server.

```bash
export DROID_CAMERA_SOCKET="$HOME/.cache/droid/robot0.sock"
```

The socket exists from camera reader initialization through
`disable_cameras()`. An existing path prevents startup. After a crash, check
that the old process has exited before removing a leftover socket.

## Read one image from another process

This example uses Python's standard library. Set the same path in the client.

```python
import json
import os
import socket

with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
    client.connect(os.environ["DROID_CAMERA_SOCKET"])
    with client.makefile("rb") as stream:
        request = {"op": "snapshot", "camera_id": "38651013_right"}
        client.sendall(json.dumps(request).encode() + b"\n")
        header = json.loads(stream.readline())
        if "error" in header:
            raise RuntimeError(header["error"])
        pixels = stream.read(header["nbytes"])
        if len(pixels) != header["nbytes"]:
            raise EOFError("Incomplete frame")
```

With NumPy, use `np.frombuffer(pixels, np.uint8).reshape(header["shape"])`.
For a live view, keep the connection open and repeat the request with
`request["after_ms"] = header["timestamp_ms"]`. Slow clients skip intermediate frames.

## Protocol

Send one UTF-8 JSON object per line (up to 4096 bytes including LF).
Read one JSON line back. Only a successful snapshot has a binary payload,
immediately after the LF. Read exactly `nbytes` before reading another line.
Errors return `{"error":"..."}`. Reconnect after a failed or incomplete transfer.

- `{"op":"camera_info"}` returns `cameras` keyed by the published view IDs.
  Each includes the image shape, configured `camera_fps` and ZED calibration
  (`cameraMatrix`, `distCoeffs`) at capture resolution. The map is empty until
  the first frame. Only views already acquired by this reader are available.
- `{"op":"status"}` reports whether the reader is running. During capture it
  includes errors, recording and calibration flags, `buffer_sequence`, per-view
  `age_ms` after the first frame and mean buffer publication `fps` after the second.
- `{"op":"snapshot","camera_id":"38651013_right"}` waits up to three seconds
  for a frame newer than the request. Supply `after_ms` to use a specific
  lower bound instead, or `0` for the latest fresh frame. Reset boundaries and
  the 250 ms age limit still apply. Snapshots are unavailable during calibration
  and DROID SVO recording.

Snapshot headers include `camera_id`, `requested_ms`, `timestamp_ms` (ZED IMAGE
time), `buffer_sequence`, `format` (`BGR8`), `shape` (height, width, channels)
and `nbytes`. Times are Unix epoch milliseconds. Pixels are uncompressed,
row-major, in the physical camera view before EXPO resizing and mirroring.
