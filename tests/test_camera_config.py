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


@pytest.mark.parametrize("eyes", [("left", "right"), ("right", "left")])
@pytest.mark.parametrize("launch", [True, False])
def test_requested_capture_settings_and_only_selected_eyes(cameras, eyes, launch):
    _, RobotEnv, SDK = cameras
    views = dict(zip(("38651013", "15577469"), ([eye] for eye in eyes)))
    settings = {
        "varied_camera": {"capture_resolution": "1080p", "camera_fps": 15},
        "hand_camera": {"capture_resolution": "720p", "camera_fps": 30},
    }
    env = RobotEnv(camera_kwargs=settings, camera_views=views,
                   camera_serials=list(views), wrist_camera_serial="15577469",
                   robot_server_ip="test-nuc", robot_server_port=4243, launch_controller=launch)
    observations, _ = env.read_cameras()
    env.camera_reader.disable_cameras()
    assert env.camera_reader._capture_interval == 1 / 15
    env._robot.server.connect.assert_called_once_with("tcp://test-nuc:4243")
    env._robot.server.launch_robot.assert_called_once_with()
    assert env._robot.server.launch_controller.call_count == int(launch)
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
