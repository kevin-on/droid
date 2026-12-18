"""Exercise workstation camera configuration with a fake ZED SDK; no hardware."""
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
FILES = (
    "droid/camera_utils/camera_readers/zed_camera.py",
    "droid/camera_utils/wrappers/multi_camera_wrapper.py",
    "droid/misc/server_interface.py",
    "droid/robot_env.py",
)


@pytest.fixture
def cameras(monkeypatch):
    def module(name, **values):
        result = ModuleType(name)
        result.__dict__.update(values)
        monkeypatch.setitem(sys.modules, name, result)
        return result

    for name in ("droid", "droid.camera_utils", "droid.camera_utils.camera_readers",
                 "droid.camera_utils.wrappers", "droid.misc", "droid.calibration", "pyzed"):
        module(name, __path__=[])
    module("droid.misc.parameters", hand_camera_id="15577469", nuc_ip="unused")
    module("droid.misc.time", time_ms=lambda: 123)
    module("droid.misc.transformations", change_pose_frame=lambda pose, _: pose)
    module("zerorpc", Client=Mock())
    module("droid.calibration.calibration_utils", load_calibration_info=lambda: {})
    module("droid.camera_utils.info", camera_type_dict={}, get_camera_type=lambda _: "varied_camera")
    module("gym", Env=object)

    class InitParameters(SimpleNamespace):
        def set_from_serial_number(self, serial):
            self.serial = serial

    class Mat:
        def get_data(self):
            return self.data

    class Camera:
        opened = []

        @staticmethod
        def get_device_list():
            return [SimpleNamespace(serial_number=serial)
                    for serial in (38651013, 15577469, 29838012, 12841040)]

        def open(self, params):
            self.params = params
            self.retrieved = []
            self.closed = False
            self.opened.append(self)
            return 0

        def get_camera_information(self):
            intrinsics = SimpleNamespace(fx=1, fy=1, cx=0, cy=0, disto=[])
            return SimpleNamespace(camera_configuration=SimpleNamespace(
                calibration_parameters=SimpleNamespace(left_cam=intrinsics, right_cam=intrinsics)))

        def grab(self, _):
            return 0

        def get_timestamp(self, _):
            return SimpleNamespace(get_milliseconds=lambda: 123)

        def retrieve_image(self, frame, view, **_):
            self.retrieved.append(view)
            frame.data = np.full((2, 3, 3), {"LEFT": 17, "RIGHT": 29, "SIDE_BY_SIDE": 41}[view], np.uint8)
            return 0

        def retrieve_measure(self, *_args, **_kwargs):
            raise AssertionError("RGB-only profiles must not retrieve depth")

        def close(self):
            self.closed = True

    module("pyzed.sl", Camera=Camera, Mat=Mat, InitParameters=InitParameters,
           RuntimeParameters=SimpleNamespace, Resolution=lambda *size: size,
           RESOLUTION=SimpleNamespace(HD1080="1080p", HD720="720p", HD2K="2k"),
           FLIP_MODE=SimpleNamespace(OFF=0), DEPTH_MODE=SimpleNamespace(NONE="none"),
           ERROR_CODE=SimpleNamespace(SUCCESS=0), TIME_REFERENCE=SimpleNamespace(IMAGE=0),
           VIEW=SimpleNamespace(LEFT="LEFT", RIGHT="RIGHT", SIDE_BY_SIDE="SIDE_BY_SIDE"))
    loaded = []
    for path in FILES:
        name = path[:-3].replace("/", ".")
        spec = importlib.util.spec_from_file_location(name, ROOT / path)
        actual = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, name, actual)
        spec.loader.exec_module(actual)
        loaded.append(actual)
    return loaded[0].ZedCamera, loaded[-1].RobotEnv, Camera


def test_preflight_reports_only_available_serials_without_opening_cameras(cameras, monkeypatch):
    from droid.camera_utils.camera_readers.zed_camera import available_zed_serials, sl

    _, _, sdk = cameras
    monkeypatch.setattr(sl, "CAMERA_STATE", SimpleNamespace(AVAILABLE=1), raising=False)
    monkeypatch.setattr(sdk, "get_device_list", lambda: [
        SimpleNamespace(serial_number=38651013, camera_state=1),
        SimpleNamespace(serial_number=15577469, camera_state=0),
    ])
    assert available_zed_serials() == {"38651013"}
    assert not sdk.opened


@pytest.mark.parametrize("eyes", [("left", "right"), ("right", "left")])
def test_requested_capture_settings_and_only_selected_eyes(cameras, eyes):
    _, RobotEnv, SDK = cameras
    views = dict(zip(("38651013", "15577469"), ([eye] for eye in eyes)))
    settings = {
        "varied_camera": {"capture_resolution": "1080p", "camera_fps": 15},
        "hand_camera": {"capture_resolution": "720p", "camera_fps": 30},
    }
    env = RobotEnv(camera_kwargs=settings, camera_views=views,
                   camera_serials=list(views), wrist_camera_serial="15577469",
                   robot_server_ip="test-nuc", robot_server_port=4243)
    observations, _ = env.read_cameras()
    env.camera_reader.disable_cameras()
    assert env.camera_reader._capture_interval == 1 / 15
    env._robot.server.connect.assert_called_once_with("tcp://test-nuc:4243")
    env._robot.server.get_robot_state.assert_called_once_with()
    assert set(observations["image"]) == {serial + "_" + eye[0] for serial, eye in views.items()}
    assert len(SDK.opened) == 2
    for camera in SDK.opened:
        serial = str(camera.params.serial)
        wrist = serial == "15577469"
        assert camera.params.camera_resolution == ("720p" if wrist else "1080p")
        assert camera.params.camera_fps == (30 if wrist else 15)
        assert camera.params.depth_mode == "none"
        assert camera.params.enable_right_side_measure is False
        assert set(camera.retrieved) == {views[serial][0].upper()}
        expected_pixel = 17 if views[serial] == ["left"] else 29
        np.testing.assert_array_equal(observations["image"][serial + "_" + views[serial][0]], expected_pixel)
    assert all("image_views" not in options for options in settings.values())
    assert all(camera.closed for camera in SDK.opened)


def test_capture_settings_are_per_camera_and_reopen_when_changed(cameras):
    ZedCamera, _, SDK = cameras
    camera = ZedCamera(SimpleNamespace(serial_number=38651013))
    camera.set_reading_parameters(image_views=["right"], capture_resolution="720p", camera_fps=30)
    camera.set_trajectory_mode()
    assert (SDK.opened[0].params.camera_resolution, SDK.opened[0].params.camera_fps) == ("720p", 30)
    camera.set_trajectory_mode()
    assert len(SDK.opened) == 1
    camera.set_reading_parameters(image_views=["right"], capture_resolution="1080p", camera_fps=15)
    camera.set_trajectory_mode()
    images, _ = camera.read_camera()
    camera._right_img.data.fill(0)  # The SDK can reuse its Mat as soon as read_camera returns.
    np.testing.assert_array_equal(images["image"]["38651013_right"], 29)
    assert SDK.opened[0].closed
    assert len(SDK.opened) == 2
    assert (SDK.opened[1].params.camera_resolution, SDK.opened[1].params.camera_fps) == ("1080p", 15)
    assert SDK.opened[1].retrieved == ["RIGHT"]


def test_failed_grab_reports_camera_and_sdk_error(cameras):
    ZedCamera, _, SDK = cameras
    camera = ZedCamera(SimpleNamespace(serial_number=38651013))
    camera.set_reading_parameters()
    camera.set_trajectory_mode()
    SDK.opened[0].grab = lambda _: "CAMERA_NOT_DETECTED"
    with pytest.raises(RuntimeError, match="ZED 38651013 grab failed: CAMERA_NOT_DETECTED"):
        camera.read_camera()


@pytest.mark.parametrize("settings,view", [
    ({"image_views": ["left"]}, "LEFT"),
    ({"image_views": ["right"]}, "RIGHT"),
    ({"concatenate_images": True}, "SIDE_BY_SIDE"),
])
def test_retrieve_failure_cannot_reuse_previous_image(cameras, settings, view):
    ZedCamera, _, SDK = cameras
    camera = ZedCamera(SimpleNamespace(serial_number=38651013))
    camera.set_reading_parameters(**settings)
    camera.set_trajectory_mode()
    camera.read_camera()  # The SDK Mat still contains this frame if the next retrieval fails.
    SDK.opened[0].retrieve_image = lambda *args, **kwargs: "SDK_ERROR"
    with pytest.raises(RuntimeError, match=f"38651013 {view} retrieve_image failed: SDK_ERROR"):
        camera.read_camera()


@pytest.mark.parametrize("settings", [
    {"image_views": []}, {"image_views": ["left", "left"]}, {"image_views": ["other"]},
    {"capture_resolution": "2k"}, {"camera_fps": 10}, {"capture_resolution": "1080p", "camera_fps": 60},
])
def test_invalid_capture_settings(cameras, settings):
    ZedCamera, _, _ = cameras
    camera = ZedCamera(SimpleNamespace(serial_number=38651013))
    with pytest.raises(ValueError):
        camera.set_reading_parameters(**settings)


def test_depth_changes_reopen_camera(cameras):
    ZedCamera, _, SDK = cameras
    camera = ZedCamera(SimpleNamespace(serial_number=38651013))
    for depth in (False, True, False):
        camera.set_reading_parameters(depth=depth)
        camera.set_trajectory_mode()
        assert SDK.opened[-1].params.enable_right_side_measure is depth
        assert (getattr(SDK.opened[-1].params, "depth_mode", None) == "none") is not depth
    assert len(SDK.opened) == 3


def test_selected_views_limit_devices_and_use_static_side_settings(cameras):
    _, RobotEnv, SDK = cameras
    env = RobotEnv(camera_serials=[29838012, 12841040, 999], wrist_camera_serial=12841040,
                   camera_views={29838012: ["left"]}, camera_kwargs={"static_camera": {"camera_fps": 15}},
                   image_processor=lambda image: image + 1)
    try:
        observations, _ = env.read_cameras()
        assert [(cam.params.serial, cam.params.camera_fps) for cam in SDK.opened] == [(29838012, 15)]
        assert env.camera_type_dict == {"29838012": 1}
        image, _ = env.camera_reader.snapshot("29838012_left", after_ms=122)
        np.testing.assert_array_equal(image, 17)
        np.testing.assert_array_equal(observations["prepared_images"]["29838012_left"], 18)
    finally:
        env.camera_reader.disable_cameras()


@pytest.mark.parametrize("serials,views,error", [
    ([29838012], None, "wrist"),
    ([29838012, 12841040], {"38651013": ["right"]}, "camera_serials"),
    ([999, 12841040], None, "not found"),
    ([12841040, "12841040"], None, "distinct"),
])
def test_invalid_camera_selection_opens_no_cameras(cameras, serials, views, error):
    _, RobotEnv, SDK = cameras
    with pytest.raises(ValueError, match=error):
        RobotEnv(camera_serials=serials, wrist_camera_serial=12841040, camera_views=views)
    assert not SDK.opened


def test_inactive_camera_needs_no_timestamp_and_only_this_wrist_moves(cameras, monkeypatch):
    _, RobotEnv, _ = cameras
    monkeypatch.setattr(sys.modules[RobotEnv.__module__], "change_pose_frame", lambda pose, state: pose + state)
    env = RobotEnv(camera_serials=[29838012, 12841040], wrist_camera_serial=12841040,
                   camera_kwargs={"varied_camera": {"image": False, "camera_fps": 15}})
    try:
        _, stamps = env.read_cameras()
        assert "12841040_frame_received" in stamps and "29838012_frame_received" not in stamps
        assert env.camera_reader._capture_interval == 1 / 30
        env.calibration_dict = {"15577469_right": 1, "29838012_left": 2, "12841040_right": 3, "128410401_left": 4}
        result = env.get_camera_extrinsics({"cartesian_position": 10})
        assert result == {**env.calibration_dict, "12841040_right": 13, "12841040_right_gripper_offset": 3}
    finally:
        env.camera_reader.disable_cameras()


def test_local_robot_uses_droid_franka_package(cameras, monkeypatch):
    _, RobotEnv, _ = cameras
    robot = Mock()
    factory = Mock(return_value=robot)
    monkeypatch.setitem(sys.modules, "droid.franka", ModuleType("droid.franka"))
    monkeypatch.setitem(sys.modules, "droid.franka.robot", SimpleNamespace(FrankaRobot=factory))
    env = RobotEnv(robot_server_ip=None, camera_views={"29838012": ["left"]})
    try:
        assert env._robot is robot
        factory.assert_called_once_with()
    finally:
        env.camera_reader.disable_cameras()
