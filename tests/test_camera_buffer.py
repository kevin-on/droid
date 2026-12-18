"""Real capture threads with controlled camera reads; no SDK or robot hardware."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import importlib.util
import json
from pathlib import Path
from queue import Empty, Queue
import socket
import sys
import tempfile
import threading
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


def frame(serial, value, timestamp=1000):
    return ({"image": {serial + "_left": np.full((2, 3, 3), value, np.uint8)}},
            {serial + "_frame_received": timestamp})


@pytest.fixture
def reader(monkeypatch):
    cleanup = threading.Event()
    cameras = {}
    for serial in ("side", "wrist"):
        camera = SimpleNamespace(serial_number=serial, is_hand_camera=serial == "wrist", camera_fps=30,
                                 high_res_calibration=False, skip_reading=False, frames=Queue(), entered=threading.Event(),
                                 failed=threading.Event(), reading=False)

        def read(camera=camera):
            camera.reading = True
            camera.entered.set()
            try:
                while not cleanup.is_set():
                    try:
                        result = camera.frames.get(timeout=0.01)
                    except Empty:
                        continue
                    if isinstance(result, Exception):
                        camera.failed.set()
                        raise result
                    return result
                raise RuntimeError("Test cleanup")
            finally:
                camera.reading = False

        camera.read_camera = Mock(side_effect=read)
        camera.is_running = lambda: True
        camera.get_intrinsics = lambda serial=serial: {serial + "_left": {"cameraMatrix": np.eye(3)}}
        for method in ("set_reading_parameters", "set_trajectory_mode", "set_calibration_mode",
                       "disable_camera", "start_recording", "stop_recording"):
            def mutate(*_, **__):
                assert not any(cam.reading for cam in cameras.values())
            setattr(camera, method, Mock(side_effect=mutate))
        cameras[serial] = camera

    zed = ModuleType("droid.camera_utils.camera_readers.zed_camera")
    zed.gather_zed_cameras = lambda *_: list(cameras.values())
    zed.zed_init_lock = nullcontext
    info = ModuleType("droid.camera_utils.info")
    info.get_camera_type = lambda _: "varied_camera"
    monkeypatch.setitem(sys.modules, zed.__name__, zed)
    monkeypatch.setitem(sys.modules, info.__name__, info)
    source = Path(__file__).resolve().parents[1] / "droid/camera_utils/wrappers/multi_camera_wrapper.py"
    spec = importlib.util.spec_from_file_location("camera_buffer_test_wrapper", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "time_ms", lambda: 1002)
    wrapper = module.MultiCameraWrapper(camera_serials=list(cameras), wrist_camera_serial="wrist")
    for camera in cameras.values():
        camera.set_trajectory_mode.reset_mock()
    try:
        yield wrapper, cameras
    finally:
        cleanup.set()
        wrapper.disable_cameras()


def test_capture_starts_before_first_read_and_publishes_complete_latest_snapshots(reader):
    wrapper, cameras = reader
    wrapper._FRAME_TIMEOUT_SECONDS = 1
    assert all(camera.entered.wait(1) for camera in cameras.values())
    cameras["side"].frames.put(frame("side", 1))
    with ThreadPoolExecutor(1) as foreground:
        result = foreground.submit(wrapper.read_cameras)
        assert all(camera.entered.wait(1) for camera in cameras.values())
        assert not result.done()  # A side frame alone is never published.
        cameras["wrist"].frames.put(frame("wrist", 1))
        first, timestamps = result.result(timeout=1)
    assert set(first["image"]) == {"side_left", "wrist_left"}
    for _ in range(3):
        assert wrapper.read_cameras()[0] is first
    assert all(camera.read_camera.call_count <= 2 for camera in cameras.values())

    wrapper.require_fresh(1000)
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 2, 1001))
    second, _ = wrapper.read_cameras()
    assert second is not first
    assert timestamps == {"side_frame_received": 1000, "wrist_frame_received": 1000}
    for serial in cameras:
        np.testing.assert_array_equal(first["image"][serial + "_left"], 1)
        np.testing.assert_array_equal(second["image"][serial + "_left"], 2)
        assert not np.shares_memory(first["image"][serial + "_left"], second["image"][serial + "_left"])


@pytest.mark.parametrize("bad_time", [751, 1003])
def test_stale_or_future_camera_cannot_hide_behind_valid_sibling(reader, bad_time):
    wrapper, cameras = reader
    wrapper._FRAME_TIMEOUT_SECONDS = 0.05
    cameras["side"].frames.put(frame("side", 1, bad_time))
    cameras["wrist"].frames.put(frame("wrist", 1, 1002))
    with pytest.raises(TimeoutError, match="No fresh"):
        wrapper.read_cameras()
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 2, 1002))
    result, _ = wrapper.read_cameras()
    assert all(np.all(image == 2) for image in result["image"].values())


def test_reset_requires_every_camera_strictly_after_boundary(reader):
    wrapper, cameras = reader
    wrapper._FRAME_TIMEOUT_SECONDS = 0.05
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 1))
    wrapper.read_cameras()
    wrapper.require_fresh(1000)
    cameras["side"].frames.put(frame("side", 2, 1000))
    cameras["wrist"].frames.put(frame("wrist", 2, 1001))
    with pytest.raises(TimeoutError, match="No fresh"):
        wrapper.read_cameras()
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 3, 1001))
    result, _ = wrapper.read_cameras()
    assert all(np.all(image == 3) for image in result["image"].values())


def test_missing_sdk_timestamp_fails_instead_of_reusing_old_snapshot(reader):
    wrapper, cameras = reader
    wrapper._FRAME_TIMEOUT_SECONDS = 0.1
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 1))
    wrapper.read_cameras()
    cameras["side"].frames.put(({"image": {}}, {}))
    cameras["wrist"].frames.put(frame("wrist", 2))
    with wrapper._capture_condition:
        assert wrapper._capture_condition.wait_for(lambda: wrapper._capture_error is not None, timeout=1)
    with pytest.raises(KeyError, match="side_frame_received"):
        wrapper.read_cameras()


@pytest.mark.parametrize("operation", ["set_trajectory_mode", "set_calibration_mode", "start_recording",
                                       "stop_recording", "disable_cameras"])
def test_error_is_prompt_but_sdk_mutations_wait_for_sibling_and_restart_clears_error(reader, tmp_path, operation):
    wrapper, cameras = reader
    wrapper._FRAME_TIMEOUT_SECONDS = 0.05
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 1))
    wrapper.read_cameras()
    failure = RuntimeError("Camera disconnected")
    cameras["side"].frames.put(failure)
    with wrapper._capture_condition:
        assert wrapper._capture_condition.wait_for(lambda: wrapper._capture_error is not None, timeout=1)
    with pytest.raises(RuntimeError, match="Camera disconnected") as error:
        wrapper.read_cameras()
    assert error.value is failure
    assert cameras["wrist"].entered.wait(1)
    args = ("side",) if operation == "set_calibration_mode" else ((str(tmp_path),) if operation == "start_recording" else ())
    with pytest.raises(TimeoutError, match="has not stopped"):
        getattr(wrapper, operation)(*args)
    for camera in cameras.values():
        for method in ("set_trajectory_mode", "set_calibration_mode", "disable_camera", "start_recording", "stop_recording"):
            getattr(camera, method).assert_not_called()
    cameras["wrist"].frames.put(frame("wrist", 1))
    getattr(wrapper, operation)(*args)
    if operation == "disable_cameras":
        wrapper.set_trajectory_mode()
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 2, 1001))
    result, _ = wrapper.read_cameras()
    assert all(np.all(image == 2) for image in result["image"].values())


def test_snapshot_uses_only_requested_timestamp_and_owns_raw_image(reader):
    wrapper, cameras = reader
    cameras["side"].frames.put(frame("side", 1, 1001))
    cameras["wrist"].frames.put(frame("wrist", 2, 1000))
    data, original_stamps = wrapper.read_cameras()
    image, stamps = wrapper.snapshot("side_left", after_ms=1000, timeout=1)
    assert stamps["side_frame_received"] == 1001
    assert stamps["buffer_sequence"] == 1
    image[:] = 5
    stamps.clear()
    np.testing.assert_array_equal(data["image"]["side_left"], 1)
    assert original_stamps["side_frame_received"] == 1001
    with pytest.raises(TimeoutError):
        wrapper.snapshot("wrist_left", after_ms=1000, timeout=0.02)
    with pytest.raises(RuntimeError, match="unavailable"):
        wrapper.snapshot("side_right", after_ms=0)
    assert wrapper.read_cameras()[0] is data  # Snapshot never advanced the rollout boundary.


def test_snapshot_respects_reset_and_does_not_restart_producer(reader):
    wrapper, cameras = reader
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 1))
    wrapper.read_cameras()
    wrapper.require_fresh(1000)
    with pytest.raises(TimeoutError):
        wrapper.snapshot("side_left", after_ms=999, timeout=0.02)
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 2, 1001))
    image, _ = wrapper.snapshot("side_left", after_ms=999, timeout=1)
    np.testing.assert_array_equal(image, 2)
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 3, 1002))
    wrapper.stop_background_reading()
    with pytest.raises(RuntimeError, match="unavailable"):
        wrapper.snapshot("side_left", after_ms=0)
    assert wrapper._capture_thread is None


@pytest.fixture
def camera_socket(monkeypatch, request):
    # Unix socket paths have a small platform-specific limit.
    with tempfile.TemporaryDirectory(dir="/tmp") as directory:
        path = Path(directory) / "camera.sock"
        monkeypatch.setenv("DROID_CAMERA_SOCKET", str(path))
        monkeypatch.setattr("droid.camera_utils.camera_server.time_ms", lambda: 1000)
        wrapper, cameras = request.getfixturevalue("reader")
        yield path, wrapper, cameras


def connect(path):
    client = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    client.settimeout(1)
    client.connect(str(path))
    return client


def test_camera_socket_fresh_capture_and_independent_clients(camera_socket):
    path, wrapper, cameras = camera_socket
    for serial, camera in cameras.items():
        camera.frames.put(frame(serial, 1))
    first, _ = wrapper.read_cameras()
    with connect(path) as viewer, viewer.makefile("rb") as stream, connect(path) as other, other.makefile("rb") as info:
        viewer.sendall(b'{"op":"snapshot","camera_id":"side_left"}\n')
        other.sendall(b'{"op":"camera_info"}\n{"op":"status"}\n')
        views = json.loads(info.readline())["cameras"]
        assert set(views) == {"side_left", "wrist_left"}
        assert views["side_left"] == {"camera_fps": 30, "shape": [2, 3, 3],
                                      "intrinsics": {"cameraMatrix": np.eye(3).tolist()}}
        status = json.loads(info.readline())
        assert status["running"] and status["age_ms"]["side_left"] == 2
        assert wrapper.read_cameras()[0] is first
        for serial, camera in cameras.items():
            camera.frames.put(frame(serial, 2, 1001))
        header = json.loads(stream.readline())
        assert header["requested_ms"] == 1000 and header["timestamp_ms"] == 1001
        assert header["format"] == "BGR8" and header["shape"] == [2, 3, 3]
        assert stream.read(header["nbytes"]) == bytes([2]) * 18

        wrapper.require_fresh(1001)
        viewer.sendall(b'{"op":"snapshot","camera_id":"side_left","after_ms":1001}\n')
        for serial, camera in cameras.items():
            camera.frames.put(frame(serial, 3, 1002))
        header = json.loads(stream.readline())
        assert header["timestamp_ms"] == 1002 and header["buffer_sequence"] == 3
        assert stream.read(header["nbytes"]) == bytes([3]) * 18
        other.sendall(b'{"op":"status"}\n')
        assert json.loads(info.readline())["fps"] > 0


def test_camera_socket_errors_and_shutdown(camera_socket):
    path, wrapper, cameras = camera_socket
    from droid.camera_utils.camera_server import CameraServer

    with pytest.raises(OSError):
        CameraServer(path, wrapper)
    with connect(path) as client, client.makefile("rb") as stream:
        client.sendall(b'{"op":"reset"}\n{"op":"snapshot","camera_id":null}\n')
        assert "Unknown" in json.loads(stream.readline())["error"]
        assert "camera_id" in json.loads(stream.readline())["error"]
        cameras["side"].frames.put(RuntimeError("Camera disconnected"))
        cameras["wrist"].frames.put(frame("wrist", 1))
        client.sendall(b'{"op":"snapshot","camera_id":"side_left"}\n{"op":"status"}\n')
        assert "Camera disconnected" in json.loads(stream.readline())["error"]
        status = json.loads(stream.readline())
        assert not status["running"] and status["error"] == "Camera disconnected"
        wrapper.disable_cameras()
        assert stream.read() == b""
        assert not path.exists()
