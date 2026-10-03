from copy import deepcopy

import cv2
import numpy as np

from droid.misc.parameters import hand_camera_id
from droid.misc.time import time_ms

try:
    import pyzed.sl as sl
except ModuleNotFoundError:
    print("WARNING: You have not setup the ZED cameras, and currently cannot use them")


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
        cam = ZedCamera(cam, wrist_camera_serial=wrist_camera_serial)
        all_zed_cameras.append(cam)

    return all_zed_cameras


resize_func_map = {"cv2": cv2.resize, None: None}

standard_params = dict(
    depth_minimum_distance=0.1,
    camera_resolution=sl.RESOLUTION.HD1080,
    depth_stabilization=False,
    camera_fps=15,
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
        views=None,
        capture_resolution="1080p",
        camera_fps=15,
    ):
        # Non-Permenant Values #
        self.traj_image = image
        self.traj_concatenate_images = concatenate_images
        self.traj_resolution = resolution

        # Reopen on the next mode selection if depth requirements change.
        if (getattr(self, "depth", None), getattr(self, "pointcloud", None)) != (depth, pointcloud):
            self._current_params = None
        # Permenant Values #
        self.depth = depth
        self.pointcloud = pointcloud
        self.resize_func = resize_func_map[resize_func]
        self.left_only = bool(left_only)
        self.views = tuple(views if views is not None else (['left'] if left_only else ['left', 'right']))
        if not self.views or len(set(self.views)) != len(self.views) or not set(self.views) <= {'left', 'right'}:
            raise ValueError('views must select left, right, or both')
        resolutions = {'720p': sl.RESOLUTION.HD720, '1080p': sl.RESOLUTION.HD1080}
        if capture_resolution not in resolutions or camera_fps not in (15, 30, 60):
            raise ValueError('Unsupported camera resolution/FPS')
        if capture_resolution == '1080p' and camera_fps == 60:
            raise ValueError('1080p supports at most 30 FPS')
        self.capture_resolution = capture_resolution
        self.trajectory_params = dict(standard_params, camera_resolution=resolutions[capture_resolution], camera_fps=camera_fps)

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
        change_settings = self._current_params != self.trajectory_params
        if change_settings:
            self._configure_camera(self.trajectory_params)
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
        needs_depth = bool(self.depth or self.pointcloud)
        if not needs_depth:
            # Skipping retrieve_measure alone still runs SDK neural depth.
            sl_params.depth_mode = sl.DEPTH_MODE.NONE
        sl_params.enable_right_side_measure = needs_depth
        status = self._cam.open(sl_params)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError("Camera Failed To Open")

        # Save Intrinsics #
        self.latency = int(2.5 * (1e3 / sl_params.camera_fps))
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
    def _process_frame(self, frame):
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
            raise RuntimeError(f"Camera {self.serial_number} grab failed: {err}")
        timestamp_dict[self.serial_number + "_read_end"] = time_ms()

        # Benchmark Latency #
        received_time = self._cam.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_milliseconds()
        timestamp_dict[self.serial_number + "_frame_received"] = received_time
        timestamp_dict[self.serial_number + "_estimated_capture"] = received_time - self.latency

        # Return Data #
        data_dict = {}

        if self.image:
            if self.concatenate_images:
                self._cam.retrieve_image(self._sbs_img, sl.VIEW.SIDE_BY_SIDE, resolution=self.zed_resolution)
                data_dict["image"] = {self.serial_number: self._process_frame(self._sbs_img)}
            else:
                data_dict["image"] = {}
                for eye in self.views:
                    mat = self._left_img if eye == 'left' else self._right_img
                    view = sl.VIEW.LEFT if eye == 'left' else sl.VIEW.RIGHT
                    status = self._cam.retrieve_image(mat, view, resolution=self.zed_resolution)
                    if status != sl.ERROR_CODE.SUCCESS:
                        raise RuntimeError(f"Camera {self.serial_number} {eye} retrieve failed: {status}")
                    data_dict["image"][self.serial_number + '_' + eye] = self._process_frame(mat)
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

        # Complete read (retrieve/copy/colour conversion included), distinct
        # from _read_end above, which marks only the end of grab().
        timestamp_dict[self.serial_number + "_read_return"] = time_ms()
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
