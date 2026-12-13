"""Camera routing, freshness and snapshots with a fake SDK."""
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed, wait
import fcntl
import os
import tempfile
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from test_multi_robot import load_definition

LatestFrame = load_definition("droid/camera_utils/wrappers/latest_frame.py", "LatestFrame",
                              dict(threading=threading, time=time))


def camera_wrapper(cameras):
    opened = []

    def gather(serials, wrist):
        opened.append((serials, wrist))
        return [camera for camera in cameras if serials is None or camera.serial_number in serials]

    cls = load_definition("droid/camera_utils/wrappers/multi_camera_wrapper.py", "MultiCameraWrapper", dict(
        os=os, fcntl=fcntl, tempfile=tempfile, defaultdict=defaultdict,
        ThreadPoolExecutor=ThreadPoolExecutor, as_completed=as_completed, wait=wait,
        gather_zed_cameras=gather, get_camera_type=lambda _: "unused", LatestFrame=LatestFrame,
    ))
    return cls, opened


def camera(serial, wrist=False):
    settings = {}
    return SimpleNamespace(serial_number=serial, is_hand_camera=wrist,
                           high_res_calibration=False, current_mode="trajectory",
                           set_reading_parameters=lambda **kwargs: settings.update(kwargs), settings=settings,
                           set_trajectory_mode=lambda: None, is_running=lambda: True,
                           disable_camera=lambda: None)


def test_real_camera_profiles_and_selected_eyes_are_preserved():
    side, wrist, extra = camera("21"), camera("22", True), camera("99")
    cls, opened = camera_wrapper([side, wrist, extra])
    views = {"21": ["right"], "22": ["left"]}
    wrapper = cls({"varied_camera": {"capture_resolution": "1080p", "camera_fps": 15, "depth": False},
                   "hand_camera": {"capture_resolution": "720p", "camera_fps": 15, "depth": False}},
                  ["21", "22", "99"], "22", camera_views=views)
    assert opened == [(["21", "22"], "22")]
    assert set(wrapper.camera_dict) == {"21", "22"}
    assert side.settings == dict(capture_resolution="1080p", camera_fps=15, depth=False, views=["right"])
    assert wrist.settings == dict(capture_resolution="720p", camera_fps=15, depth=False, views=["left"])
    assert extra.settings == {}


def test_snapshot_uses_running_producer_and_copies_fresh_frame():
    side = camera("21")
    reads = []
    pixels = np.full((2, 3, 4), 7, dtype=np.uint8)

    def read():
        reads.append(threading.current_thread().name)
        return {"image": {"21_left": pixels}}, {"21_frame_received": time.time_ns() / 1e6}

    side.read_camera = read
    cls, _ = camera_wrapper([side])
    wrapper = cls({}, ["21"], "21")
    wrapper.configure_buffer(fps=100, max_age_ms=250, timeout=1)
    with pytest.raises(RuntimeError, match="unavailable"):
        wrapper.snapshot("21_left", after_ms=0)
    assert reads == []
    wrapper.start_background_reading()
    try:
        reset_time = time.time_ns() / 1e6
        wrapper.require_fresh(reset_time)
        request_time = time.time_ns() / 1e6
        image, stamps = wrapper.snapshot("21_left", after_ms=request_time, timeout=1)
        assert stamps["21_frame_received"] > request_time >= reset_time
        assert wrapper._latest.after_ms == reset_time
        assert np.array_equal(image, pixels)
        assert not np.shares_memory(image, pixels)
        assert reads and set(reads) == {"camera-latest"}
        image[:] = 0
        assert pixels.min() == 7
    finally:
        wrapper.disable_cameras()


def test_freshness_timeout_and_camera_error_are_propagated():
    old_time = time.time_ns() / 1e6 - 1000
    slot = LatestFrame(lambda: ({}, {"21_frame_received": old_time}), fps=100, max_age_ms=100, timeout=0.03)
    try:
        with pytest.raises(TimeoutError, match="fresh"):
            slot.get()
    finally:
        slot.close()

    def fail():
        raise RuntimeError("SDK read failed")

    slot = LatestFrame(fail, timeout=1)
    try:
        with pytest.raises(RuntimeError, match="Background camera read failed") as error:
            slot.get()
        assert str(error.value.__cause__) == "SDK read failed"
    finally:
        slot.close()


def test_recording_waits_for_background_read_to_finish(tmp_path):
    side = camera("21")
    entered, release, recorded = threading.Event(), threading.Event(), threading.Event()
    calls = []

    def read():
        entered.set()
        assert release.wait(1)
        calls.append("read finished")
        return {"image": {}}, {"21_frame_received": time.time_ns() / 1e6}

    def start_recording(path):
        calls.append("recording")
        recorded.set()

    side.read_camera, side.start_recording = read, start_recording
    cls, _ = camera_wrapper([side])
    wrapper = cls({}, ["21"], "21")
    wrapper.configure_buffer(timeout=1)
    wrapper.start_background_reading()
    assert entered.wait(1)
    with ThreadPoolExecutor(max_workers=1) as executor:
        starting = executor.submit(wrapper.start_recording, str(tmp_path))
        try:
            assert not recorded.wait(0.02)
        finally:
            release.set()
        starting.result(timeout=1)
    assert calls == ["read finished", "recording"]
    assert wrapper._latest is None and wrapper._recording
    wrapper.disable_cameras()
