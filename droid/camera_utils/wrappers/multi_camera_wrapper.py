import fcntl
import os
import tempfile
import threading
import time
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed

from droid.camera_utils.camera_readers.zed_camera import gather_zed_cameras
from droid.camera_utils.info import get_camera_type
from droid.misc.time import time_ms


class MultiCameraWrapper:
    _MAX_FRAME_AGE_MS = 250
    _FRAME_TIMEOUT_SECONDS = 10

    def __init__(self, camera_kwargs={}, camera_serials=None, wrist_camera_serial=None, camera_views=None,
                 image_processor=None):
        self._image_processor = image_processor
        self._camera_server = None
        self._capture_condition = threading.Condition()
        self._capture_thread = None
        self._fresh_after_ms = 0
        self._recording = False
        self._calibrating = False
        # The profile limits which devices belong to this robot. Open only the requested views.
        if camera_serials is not None:
            camera_serials = [str(serial) for serial in camera_serials]
            if not camera_serials or len(set(camera_serials)) != len(camera_serials):
                raise ValueError("camera_serials must select distinct cameras")
        if camera_views is not None:
            views = {str(serial): eyes for serial, eyes in camera_views.items()}
            if not views or len(views) != len(camera_views) or any(eyes is None for eyes in views.values()):
                raise ValueError("camera_views must specify eyes for distinct cameras")
            if camera_serials is not None and not views.keys() <= set(camera_serials):
                raise ValueError("camera_views must only select cameras in camera_serials")
            camera_serials = list(views)
        # Enumeration probes USB devices too; serialize discovery and opening
        # across the two client processes, even though their serials differ.
        lock_path = os.path.join(tempfile.gettempdir(), f"droid-zed-init-{os.getuid()}.lock")
        with open(lock_path, "a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            zed_cameras = gather_zed_cameras(camera_serials, wrist_camera_serial)
            self.camera_dict = {cam.serial_number: cam for cam in zed_cameras}

            for cam_id, camera in self.camera_dict.items():
                cam_type = get_camera_type(cam_id) if camera_serials is None else (
                    "hand_camera" if camera.is_hand_camera else "varied_camera")
                if cam_type == "varied_camera" and camera_kwargs.get(cam_type) is None:
                    cam_type = "static_camera"
                curr_cam_kwargs = camera_kwargs.get(cam_type, {})
                if camera_views is not None:
                    curr_cam_kwargs = dict(curr_cam_kwargs, image_views=views[cam_id])
                camera.set_reading_parameters(**curr_cam_kwargs)

            self.set_trajectory_mode()

        socket_path = os.environ.get("DROID_CAMERA_SOCKET")
        if socket_path:
            from droid.camera_utils.camera_server import CameraServer

            try:
                self._camera_server = CameraServer(socket_path, self)
            except Exception:
                self.disable_cameras()
                raise

    ### Calibration Functions ###
    def get_camera(self, camera_id):
        return self.camera_dict[camera_id]

    def enable_advanced_calibration(self):
        for cam in self.camera_dict.values():
            cam.enable_advanced_calibration()

    def disable_advanced_calibration(self):
        for cam in self.camera_dict.values():
            cam.disable_advanced_calibration()

    def set_calibration_mode(self, cam_id):
        # Stop the background grab thread before reconfiguring cameras.
        self.stop_background_reading()
        # If High Res Calibration, Only One Can Run #
        close_all = any([cam.high_res_calibration for cam in self.camera_dict.values()])

        if close_all:
            for curr_cam_id in self.camera_dict:
                if curr_cam_id != cam_id:
                    self.camera_dict[curr_cam_id].disable_camera()

        self.camera_dict[cam_id].set_calibration_mode()
        self._calibrating = True
        self.start_background_reading()

    def set_trajectory_mode(self):
        self.stop_background_reading()
        # If High Res Calibration, Close All #
        close_all = any(
            [cam.high_res_calibration and cam.current_mode == "calibration" for cam in self.camera_dict.values()]
        )

        if close_all:
            for cam in self.camera_dict.values():
                cam.disable_camera()

        # Put All Cameras In Trajectory Mode #
        for cam in self.camera_dict.values():
            cam.set_trajectory_mode()
        self._calibrating = False
        self.start_background_reading()

    ### Data Storing Functions ###
    def start_recording(self, recording_folderpath):
        self.stop_background_reading()
        subdir = os.path.join(recording_folderpath, "SVO")
        if not os.path.isdir(subdir):
            os.makedirs(subdir)
        for cam in self.camera_dict.values():
            filepath = os.path.join(subdir, cam.serial_number + ".svo")
            cam.start_recording(filepath)
        self._recording = True
        self.start_background_reading()

    def stop_recording(self):
        self.stop_background_reading()
        for cam in self.camera_dict.values():
            cam.stop_recording()
        self._recording = False
        self.start_background_reading()

    ### Basic Camera Functions ###
    def require_fresh(self, after_ms):
        with self._capture_condition:
            self._fresh_after_ms = after_ms

    def read_cameras(self):
        self.start_background_reading()
        return self._wait_for_frame(self._FRAME_TIMEOUT_SECONDS)

    def snapshot(self, camera_id, *, after_ms, timeout=3):
        """Copy one raw view captured after the request, without starting or resetting capture."""
        data, stamps = self._wait_for_frame(timeout, camera_id, after_ms)
        return data["image"][camera_id].copy(), stamps

    def camera_info(self):
        """Describe only the views published in the current capture session."""
        with self._capture_condition:
            if self._capture_thread is None or self._capture_stopping or self._latest is None:
                return {}
            info = {}
            for view, image in self._latest[0].get("image", {}).items():
                camera = self.camera_dict[view.rsplit("_", 1)[0]]
                intrinsics = camera.get_intrinsics().get(view, {})
                info[view] = {
                    "shape": image.shape,
                    "camera_fps": camera.camera_fps,
                    "intrinsics": {key: value.tolist() for key, value in intrinsics.items()},
                }
            return info

    def camera_status(self):
        with self._capture_condition:
            if self._capture_thread is None:
                return {"running": False}
            status = {
                "running": not self._capture_stopping and self._capture_error is None,
                "error": str(self._capture_error) if self._capture_error is not None else None,
                "buffer_sequence": self._sequence,
                "recording": self._recording,
                "calibrating": self._calibrating,
            }
            if self._latest is not None:
                data, stamps, _, _ = self._latest
                now = time_ms()
                status["age_ms"] = {
                    view: now - stamps[view.rsplit("_", 1)[0] + "_frame_received"]
                    for view in data.get("image", {})
                }
                if self._sequence > 1:
                    status["fps"] = (self._sequence - 1) / (time.monotonic() - self._first_publication)
            return status

    def _wait_for_frame(self, timeout, camera_id=None, after_ms=0):
        if timeout <= 0:
            raise ValueError("Camera timeout must be positive")
        deadline = time.monotonic() + timeout
        with self._capture_condition:
            producer = self._capture_thread
            if camera_id is not None and (producer is None or self._recording or self._calibrating):
                raise RuntimeError("Buffered camera capture is unavailable")
            if producer is None:
                return {}, {}
            while True:
                if self._capture_stopping or self._capture_thread is not producer:
                    raise RuntimeError("Camera reader stopped")
                if self._capture_error is not None:
                    raise self._capture_error
                if self._latest is not None:
                    data, timestamps, oldest, newest = self._latest
                    if camera_id is not None:
                        # A snapshot depends only on the requested camera, not the other views.
                        if camera_id not in data.get("image", {}):
                            raise RuntimeError(f"Requested camera image is unavailable: {camera_id}")
                        serial = camera_id.rsplit("_", 1)[0]
                        oldest = newest = timestamps[serial + "_frame_received"]
                    now = time_ms()
                    # SDK IMAGE timestamps and the reset boundary use epoch ms.
                    if (oldest > max(self._fresh_after_ms, after_ms) and newest <= now
                            and now - oldest <= self._MAX_FRAME_AGE_MS):
                        if camera_id is not None:
                            timestamps = dict(timestamps, buffer_sequence=self._sequence, buffer_selected_ms=now)
                        return data, timestamps
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("No fresh camera frames available")
                self._capture_condition.wait(remaining)

    def _read_cameras_blocking(self, executor, cameras):
        if len(cameras) == 1:
            return cameras[0].read_camera()
        full_obs_dict = defaultdict(dict)
        full_timestamp_dict = {}
        futures = [executor.submit(camera.read_camera) for camera in cameras]
        for future in as_completed(futures):
            data_dict, timestamp_dict = future.result()
            for key in data_dict:
                full_obs_dict[key].update(data_dict[key])
            full_timestamp_dict.update(timestamp_dict)

        return full_obs_dict, full_timestamp_dict

    def start_background_reading(self):
        with self._capture_condition:
            if self._capture_thread is not None:
                return
            cameras = [cam for cam in self.camera_dict.values() if cam.is_running() and not cam.skip_reading]
            if not cameras:
                return
            self._latest = self._capture_error = None
            self._sequence = 0
            self._capture_stopping = False
            # One snapshot needs every active camera, so pace it at the slowest FPS.
            self._capture_interval = max(1 / cam.camera_fps for cam in cameras)
            self._capture_thread = threading.Thread(target=self._capture, args=(cameras,),
                                                    name="camera-bg-reader", daemon=True)
            self._capture_thread.start()

    def _capture(self, cameras):
        with ThreadPoolExecutor(max_workers=len(cameras)) as executor:
            next_capture = time.monotonic()
            while True:
                with self._capture_condition:
                    if self._capture_stopping:
                        return
                try:
                    data, timestamps = self._read_cameras_blocking(executor, cameras)
                    if self._image_processor is not None:
                        data["prepared_images"] = {
                            key: self._image_processor(image) for key, image in data.get("image", {}).items()
                        }
                    frame_times = [timestamps[cam.serial_number + "_frame_received"] for cam in cameras]
                    snapshot = (data, timestamps, min(frame_times), max(frame_times))
                except Exception as error:
                    # Surface errors before the executor drains other camera reads.
                    with self._capture_condition:
                        self._capture_error = error
                        self._capture_condition.notify_all()
                    return
                with self._capture_condition:
                    if self._capture_stopping:
                        return
                    self._latest = snapshot
                    self._sequence += 1
                    self._capture_condition.notify_all()
                    # Avoid accumulating wake-up jitter or catching up after a slow read.
                    now = time.monotonic()
                    if self._sequence == 1:
                        self._first_publication = now
                    next_capture = max(next_capture + self._capture_interval, now)
                    self._capture_condition.wait_for(
                        lambda: self._capture_stopping, timeout=next_capture - now)

    def stop_background_reading(self):
        if self._capture_thread is None:
            return
        with self._capture_condition:
            self._capture_stopping = True
            self._capture_condition.notify_all()
        self._capture_thread.join(self._FRAME_TIMEOUT_SECONDS)
        if self._capture_thread.is_alive():
            raise TimeoutError("Camera reader has not stopped")
        with self._capture_condition:
            self._capture_thread = None
            self._latest = self._capture_error = None

    def disable_cameras(self):
        try:
            self.stop_background_reading()
        finally:
            if self._camera_server is not None:
                self._camera_server.close()
                self._camera_server = None
        for camera in self.camera_dict.values():
            camera.disable_camera()
