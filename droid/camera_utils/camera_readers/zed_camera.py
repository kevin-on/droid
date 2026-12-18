from contextlib import contextmanager
from copy import deepcopy
import fcntl
import os
import tempfile

import cv2
import numpy as np

from droid.misc.parameters import hand_camera_id
from droid.misc.time import time_ms

try:
    import pyzed.sl as sl
except ModuleNotFoundError:
    print("WARNING: You have not setup the ZED cameras, and currently cannot use them")


@contextmanager
def zed_init_lock():
    lock_path = os.path.join(tempfile.gettempdir(), f"droid-zed-init-{os.getuid()}.lock")
    with open(lock_path, "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def available_zed_serials():
    with zed_init_lock():
        return {str(camera.serial_number) for camera in sl.Camera.get_device_list()
                if camera.camera_state == sl.CAMERA_STATE.AVAILABLE}


def gather_zed_cameras(camera_serials=None, wrist_camera_serial=None):
    all_zed_cameras = []
    try:
        cameras = sl.Camera.get_device_list()
    except NameError:
        if camera_serials is not None:
            raise RuntimeError("ZED SDK is required for the selected cameras")
        return []

    if camera_serials is not None:
        camera_serials = {str(serial) for serial in camera_serials}
        missing = camera_serials - {str(cam.serial_number) for cam in cameras}
        if missing:
            raise ValueError("Requested ZED cameras not found: " + ", ".join(sorted(missing)))

    for cam in cameras:
        if camera_serials is not None and str(cam.serial_number) not in camera_serials:
            continue
        cam = ZedCamera(cam, wrist_camera_serial)
        all_zed_cameras.append(cam)

    return all_zed_cameras


resize_func_map = {"cv2": cv2.resize, None: None}

standard_params = dict(
    depth_minimum_distance=0.1,
    camera_resolution=sl.RESOLUTION.HD720,
    depth_stabilization=False,
    # 30 fps (was 60) so 3 ZEDs fit one USB3 controller. ZED only supports 15/30/60
    # at HD720, and 3x60 is what just failed -> 30 is the max for 3 HD720 cams.
    # For 60 fps with 3 cams, switch camera_resolution to sl.RESOLUTION.VGA.
    camera_fps=30,
    camera_image_flip=sl.FLIP_MODE.OFF,
)

advanced_params = dict(
    depth_minimum_distance=0.1, camera_resolution=sl.RESOLUTION.HD2K, depth_stabilization=False, camera_fps=15, camera_image_flip=sl.FLIP_MODE.OFF
)


class ZedCamera:
    def __init__(self, camera, wrist_camera_serial=None):
        # Save Parameters #
        self.serial_number = str(camera.serial_number)
        wrist_serial = hand_camera_id if wrist_camera_serial is None else str(wrist_camera_serial)
        self.is_hand_camera = self.serial_number == wrist_serial
        self.high_res_calibration = False
        self.current_mode = None
        self._current_params = None
        self._extriniscs = {}

        # Open Camera #
        print("Opening Zed: ", self.serial_number)

    def enable_advanced_calibration(self):
        self.high_res_calibration = True

    def disable_advanced_calibration(self):
        self.high_res_calibration = False

    def set_reading_parameters(
        self,
        image=True,
        depth=False,
        pointcloud=False,
        concatenate_images=False,
        resolution=(0, 0),
        resize_func=None,
        left_only=False,
        image_views=None,
        capture_resolution=None,
        camera_fps=None,
    ):
        if image_views is None:
            image_views = ("left",) if left_only else ("left", "right")
        views = tuple(image_views)
        if not views or len(set(views)) != len(views) or not set(views) <= {"left", "right"}:
            raise ValueError("image_views must select left, right, or both")
        resolutions = {"720p": sl.RESOLUTION.HD720, "1080p": sl.RESOLUTION.HD1080}
        params = dict(standard_params)
        if capture_resolution is not None:
            if capture_resolution not in resolutions:
                raise ValueError("capture_resolution must be 720p or 1080p")
            params["camera_resolution"] = resolutions[capture_resolution]
        if camera_fps is not None:
            if camera_fps not in (15, 30, 60) or (capture_resolution == "1080p" and camera_fps == 60):
                raise ValueError("Unsupported camera FPS for this resolution")
            params["camera_fps"] = camera_fps

        # Depth is set when the SDK opens the camera, outside the resolution/FPS parameters.
        if self._current_params is not None and (self.depth, self.pointcloud) != (depth, pointcloud):
            self._current_params = None
        self.traj_image = image
        self.traj_concatenate_images = concatenate_images
        self.traj_resolution = resolution
        self.depth = depth
        self.pointcloud = pointcloud
        self.resize_func = resize_func_map[resize_func]
        self.image_views = views
        self.traj_camera_params = params

    ### Camera Modes ###
    def set_calibration_mode(self):
        # Set Parameters #
        self.image = True
        self.concatenate_images = False
        self.skip_reading = False
        self.zed_resolution = sl.Resolution(0, 0)
        self.resizer_resolution = (0, 0)

        # Set Mode #
        change_settings_1 = (self.high_res_calibration) and (self._current_params != advanced_params)
        change_settings_2 = (not self.high_res_calibration) and (self._current_params != standard_params)
        if change_settings_1:
            self._configure_camera(advanced_params)
        if change_settings_2:
            self._configure_camera(standard_params)
        self.current_mode = "calibration"

    def set_trajectory_mode(self):
        # Set Parameters #
        self.image = self.traj_image
        self.concatenate_images = self.traj_concatenate_images
        self.skip_reading = not any([self.image, self.depth, self.pointcloud])

        if self.resize_func is None:
            self.zed_resolution = sl.Resolution(*self.traj_resolution)
            self.resizer_resolution = (0, 0)
        else:
            self.zed_resolution = sl.Resolution(0, 0)
            self.resizer_resolution = self.traj_resolution

        # Set Mode #
        change_settings = self._current_params != self.traj_camera_params
        if change_settings:
            self._configure_camera(self.traj_camera_params)
        self.current_mode = "trajectory"

    def _configure_camera(self, init_params):
        # Close Existing Camera #
        self.disable_camera()

        # Initialize Readers #
        self._cam = sl.Camera()
        self._sbs_img = sl.Mat()
        self._left_img = sl.Mat()
        self._right_img = sl.Mat()
        self._left_depth = sl.Mat()
        self._right_depth = sl.Mat()
        self._left_pointcloud = sl.Mat()
        self._right_pointcloud = sl.Mat()
        self._runtime = sl.RuntimeParameters()

        # Open Camera #
        self._current_params = init_params
        sl_params = sl.InitParameters(**init_params)
        sl_params.set_from_serial_number(int(self.serial_number))
        sl_params.camera_image_flip = sl.FLIP_MODE.OFF
        needs_depth = self.depth or self.pointcloud
        if not needs_depth:
            sl_params.depth_mode = sl.DEPTH_MODE.NONE
        sl_params.enable_right_side_measure = needs_depth
        status = self._cam.open(sl_params)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError("Camera Failed To Open")

        # Save Intrinsics #
        self.camera_fps = sl_params.camera_fps
        self.latency = int(2.5 * (1e3 / self.camera_fps))
        calib_params = self._cam.get_camera_information().camera_configuration.calibration_parameters
        self._intrinsics = {
            self.serial_number + "_left": self._process_intrinsics(calib_params.left_cam),
            self.serial_number + "_right": self._process_intrinsics(calib_params.right_cam),
        }

    ### Calibration Utilities ###
    def _process_intrinsics(self, params):
        intrinsics = {}
        intrinsics["cameraMatrix"] = np.array([[params.fx, 0, params.cx], [0, params.fy, params.cy], [0, 0, 1]])
        intrinsics["distCoeffs"] = np.array(list(params.disto))
        return intrinsics

    def get_intrinsics(self):
        return deepcopy(self._intrinsics)

    ### Recording Utilities ###
    def start_recording(self, filename):
        assert filename.endswith(".svo")
        recording_param = sl.RecordingParameters(filename, sl.SVO_COMPRESSION_MODE.H265)
        err = self._cam.enable_recording(recording_param)
        assert err == sl.ERROR_CODE.SUCCESS

    def stop_recording(self):
        self._cam.disable_recording()

    ### Basic Camera Utilities ###
    def _retrieve_image(self, frame, view):
        status = self._cam.retrieve_image(frame, view, resolution=self.zed_resolution)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED {self.serial_number} {view} retrieve_image failed: {status}")
        frame = deepcopy(frame.get_data())
        if len(frame.shape) == 3 and frame.shape[2] == 4:
            frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2RGB)
        if self.resizer_resolution == (0, 0):
            return frame
        return self.resize_func(frame, self.resizer_resolution)

    def read_camera(self):
        # Skip if Read Unnecesary #
        if self.skip_reading:
            return {}, {}

        # Read Camera #
        timestamp_dict = {self.serial_number + "_read_start": time_ms()}
        err = self._cam.grab(self._runtime)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED {self.serial_number} grab failed: {err}")
        timestamp_dict[self.serial_number + "_read_end"] = time_ms()

        # Benchmark Latency #
        received_time = self._cam.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_milliseconds()
        timestamp_dict[self.serial_number + "_frame_received"] = received_time
        timestamp_dict[self.serial_number + "_estimated_capture"] = received_time - self.latency

        # Return Data #
        data_dict = {}

        if self.image:
            if self.concatenate_images:
                data_dict["image"] = {self.serial_number: self._retrieve_image(self._sbs_img, sl.VIEW.SIDE_BY_SIDE)}
            else:
                data_dict["image"] = {}
                for eye in self.image_views:
                    frame, view = {"left": (self._left_img, sl.VIEW.LEFT),
                                   "right": (self._right_img, sl.VIEW.RIGHT)}[eye]
                    data_dict["image"][self.serial_number + "_" + eye] = self._retrieve_image(frame, view)
        if self.depth:
        	self._cam.retrieve_measure(self._left_depth, sl.MEASURE.DEPTH, resolution=self.zed_resolution)
        	self._cam.retrieve_measure(self._right_depth, sl.MEASURE.DEPTH_RIGHT, resolution=self.zed_resolution)
        	data_dict['depth'] = {
        		self.serial_number + '_left': self._left_depth.get_data().copy(),
        		self.serial_number + '_right': self._right_depth.get_data().copy()}
        # if self.pointcloud:
        # 	self._cam.retrieve_measure(self._left_pointcloud, sl.MEASURE.XYZRGBA, resolution=self.resolution)
        # 	self._cam.retrieve_measure(self._right_pointcloud, sl.MEASURE.XYZRGBA_RIGHT, resolution=self.resolution)
        # 	data_dict['pointcloud'] = {
        # 		self.serial_number + '_left': self._left_pointcloud.get_data().copy(),
        # 		self.serial_number + '_right': self._right_pointcloud.get_data().copy()}

        return data_dict, timestamp_dict

    def disable_camera(self):
        if self.current_mode == "disabled":
            return
        if hasattr(self, "_cam"):
            self._current_params = None
            self._cam.close()
        self.current_mode = "disabled"

    def is_running(self):
        return self.current_mode != "disabled"
