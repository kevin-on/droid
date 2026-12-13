import os
import fcntl
import tempfile
import random
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed, wait

from droid.camera_utils.camera_readers.zed_camera import gather_zed_cameras
from droid.camera_utils.info import get_camera_type
from .latest_frame import LatestFrame


class MultiCameraWrapper:
    def __init__(self, camera_kwargs={}, camera_serials=None, wrist_camera_serial=None, camera_views=None):
        self._latest = None
        self._buffer_settings = None
        self._processor = None
        self._executor = None
        self._recording = False
        self._calibrating = False
        # Policy views also select the physical devices. An explicit serial list
        # remains an allowlist.
        if camera_views is not None:
            camera_serials = (list(camera_views) if camera_serials is None else
                              [str(serial) for serial in camera_serials if str(serial) in camera_views])
        # ZED enumeration probes USB devices and can collide with another
        # process opening a different camera. Serialize discovery + initialization.
        lock_path = os.path.join(tempfile.gettempdir(), f"droid-zed-init-{os.getuid()}.lock")
        with open(lock_path, "a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            # Open Cameras #
            zed_cameras = gather_zed_cameras(camera_serials, wrist_camera_serial)
            self.camera_dict = {cam.serial_number: cam for cam in zed_cameras}

            # Set Correct Parameters #
            for cam_id in self.camera_dict.keys():
                cam_type = get_camera_type(cam_id)
                if camera_serials is not None:
                    cam_type = "hand_camera" if self.camera_dict[cam_id].is_hand_camera else "varied_camera"
                curr_cam_kwargs = camera_kwargs.get(cam_type)
                if curr_cam_kwargs is None:
                    # EXPO-FT calls the side-camera settings "static_camera".
                    curr_cam_kwargs = camera_kwargs.get("static_camera", {}) if cam_type == "varied_camera" else {}
                curr_cam_kwargs = dict(curr_cam_kwargs)
                if camera_views is not None:
                    curr_cam_kwargs['views'] = camera_views[cam_id]
                self.camera_dict[cam_id].set_reading_parameters(**curr_cam_kwargs)

            # Launch Camera #
            self.set_trajectory_mode()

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
        self._stop_buffer()
        self._calibrating = True
        # If High Res Calibration, Only One Can Run #
        close_all = any([cam.high_res_calibration for cam in self.camera_dict.values()])

        if close_all:
            for curr_cam_id in self.camera_dict:
                if curr_cam_id != cam_id:
                    self.camera_dict[curr_cam_id].disable_camera()

        self.camera_dict[cam_id].set_calibration_mode()

    def set_trajectory_mode(self):
        self._stop_buffer()
        self._calibrating = False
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

    ### Data Storing Functions ###
    def start_recording(self, recording_folderpath):
        self._stop_buffer()
        self._recording = True
        subdir = os.path.join(recording_folderpath, "SVO")
        if not os.path.isdir(subdir):
            os.makedirs(subdir)
        for cam in self.camera_dict.values():
            filepath = os.path.join(subdir, cam.serial_number + ".svo")
            cam.start_recording(filepath)

    def stop_recording(self):
        self._recording = False
        for cam in self.camera_dict.values():
            cam.stop_recording()

    ### Basic Camera Functions ###
    def configure_buffer(self, processor=None, *, fps=30, max_age_ms=250, timeout=10):
        self._stop_buffer()
        self._processor = processor
        self._buffer_settings = dict(fps=fps, max_age_ms=max_age_ms, timeout=timeout)

    def _stop_buffer(self):
        if self._latest is not None:
            self._latest.close()
            self._latest = None

    def stop_background_reading(self):
        self._stop_buffer()

    def _slot(self):
        if self._latest is None:
            self._latest = LatestFrame(self._read_prepared, **self._buffer_settings)
        return self._latest

    def require_fresh(self, after_ms):
        if self._buffer_settings is not None:
            self._slot().require_fresh(after_ms)

    def _read_prepared(self):
        data, stamps = self._read_cameras_blocking()
        if self._processor is not None:
            data = self._processor(data)
        return data, stamps

    def read_cameras(self):
        if self._buffer_settings is not None and not self._recording and not self._calibrating and self.camera_dict:
            return self._slot().get()
        return self._read_cameras_blocking()

    def start_background_reading(self):
        """Prime the configured producer during opt-in client setup, not Capture."""
        if self._buffer_settings is None or self._recording or self._calibrating or not self.camera_dict:
            raise RuntimeError('Buffered camera capture is unavailable')
        self._slot().start()

    def snapshot(self, camera_id, *, after_ms, timeout=3):
        """Copy a raw frame from an already running buffer, without SDK access."""
        slot = self._latest
        if slot is None or self._recording or self._calibrating:
            raise RuntimeError('Buffered camera capture is unavailable')
        serial = camera_id.rsplit('_', 1)[0]
        data, stamps = slot.get(after_ms=after_ms, timeout=timeout,
                               timestamp_key=serial + '_frame_received', start=False)
        if slot is not self._latest:
            raise RuntimeError('Camera buffer changed during capture')
        if camera_id not in data.get('image', {}):
            raise RuntimeError('Requested camera image is unavailable')
        # Buffer values own SDK copies. Copy outside its condition lock.
        return data['image'][camera_id].copy(), stamps

    def _read_cameras_blocking(self):
        full_obs_dict = defaultdict(dict)
        full_timestamp_dict = {}

        running_cam_ids = [
            cam_id for cam_id in self.camera_dict
            if self.camera_dict[cam_id].is_running()
        ]

        if len(running_cam_ids) <= 1:
            for cam_id in running_cam_ids:
                data_dict, timestamp_dict = self.camera_dict[cam_id].read_camera()
                for key in data_dict:
                    full_obs_dict[key].update(data_dict[key])
                full_timestamp_dict.update(timestamp_dict)
        else:
            def _read(cam_id):
                return cam_id, self.camera_dict[cam_id].read_camera()

            if self._executor is None:
                self._executor = ThreadPoolExecutor(max_workers=len(self.camera_dict), thread_name_prefix='camera-read')
            futures = {self._executor.submit(_read, cam_id): cam_id for cam_id in running_cam_ids}
            try:
                for future in as_completed(futures):
                    cam_id, (data_dict, timestamp_dict) = future.result()
                    for key in data_dict:
                        full_obs_dict[key].update(data_dict[key])
                    full_timestamp_dict.update(timestamp_dict)
            finally:
                # Joining the producer must imply every SDK read has finished,
                # even if one camera failed while another was still in grab().
                # A stuck read keeps the producer alive, so close() times out
                # without allowing a concurrent camera mode change or release.
                wait(futures)

        return full_obs_dict, full_timestamp_dict

    def disable_cameras(self):
        self._stop_buffer()
        if self._executor is not None:
            self._executor.shutdown(wait=True)
            self._executor = None
        for camera in self.camera_dict.values():
            camera.disable_camera()
