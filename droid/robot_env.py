from copy import deepcopy

import gym
import time
import numpy as np

from droid.calibration.calibration_utils import load_calibration_info
from droid.camera_utils.info import camera_type_dict
from droid.camera_utils.wrappers.multi_camera_wrapper import MultiCameraWrapper
from droid.misc.parameters import hand_camera_id, nuc_ip
from droid.misc.server_interface import ServerInterface
from droid.misc.time import time_ms
from droid.misc.transformations import change_pose_frame


class RobotEnv(gym.Env):
    def __init__(
        self,
        action_space="cartesian_velocity",
        gripper_action_space=None,
        camera_kwargs={},
        do_reset=False,
        reset_joints=None,
        randomize_low=None,
        randomize_high=None,
        server_port=4242,
        robot_server_ip=nuc_ip,
        robot_server_port=None,
        launch_controller=True,
        camera_serials=None,
        wrist_camera_serial=hand_camera_id,
        blank_camera_serials=(),
        camera_views=None,
    ):
        # Initialize Gym Environment
        super().__init__()

        # Keep the existing server_port argument while accepting EXPO-FT's name.
        if robot_server_port is not None:
            if server_port != 4242 and server_port != robot_server_port:
                raise ValueError("Conflicting server_port and robot_server_port")
            server_port = robot_server_port
        self.hand_camera_id = str(wrist_camera_serial) if wrist_camera_serial is not None else hand_camera_id
        if camera_serials is not None:
            camera_serials = [str(serial) for serial in camera_serials]
            if not camera_serials or self.hand_camera_id not in camera_serials:
                raise ValueError("camera_serials must include the configured wrist camera")

        # TODO: Remove temporary blank-camera support once all cameras are connected.
        # Test-only virtual cameras retain their configured identity, but never
        # open a ZED device. The EXPO observation layer supplies their pixels.
        if not isinstance(blank_camera_serials, (list, tuple)):
            raise ValueError("blank_camera_serials must be a list of serials")
        self.blank_camera_serials = tuple(str(serial) for serial in blank_camera_serials)
        if self.blank_camera_serials and (
            camera_serials is None or not set(self.blank_camera_serials).issubset(camera_serials)
        ):
            raise ValueError("blank_camera_serials must be a subset of explicit camera_serials")
        real_camera_serials = (None if camera_serials is None else
                               [serial for serial in camera_serials if serial not in self.blank_camera_serials])

        # Define Action Space #
        assert action_space in ["cartesian_position", "joint_position", "cartesian_velocity", "joint_velocity"]
        self.action_space = action_space
        self.gripper_action_space = gripper_action_space
        self.check_action_range = "velocity" in action_space

        # Robot Configuration
        self.reset_joints_high = np.array([0, -1 / 5 * np.pi, 0, -4 / 5 * np.pi, 0, 3 / 5 * np.pi, 0.0])

        default_reset_joints = np.array([0.06480510532855988, 0.6547866463661194, -0.05229197070002556, -1.8198466300964355, -0.09882431477308273, 2.4260456562042236, 0.0662999376654625])
        self.reset_joints = (
            np.asarray(reset_joints, dtype=np.float64) if reset_joints is not None else default_reset_joints
        )

        self.randomize_low = np.array(randomize_low) if randomize_low is not None else np.zeros(6)
        self.randomize_high = np.array(randomize_high) if randomize_high is not None else np.zeros(6)

        self.DoF = 7 if ('cartesian' in action_space) else 8
        self.control_hz = 30

        if robot_server_ip is None:
            from franka.robot import FrankaRobot

            self._robot = FrankaRobot()
        else:
            self._robot = ServerInterface(ip_address=robot_server_ip, port=server_port, launch=launch_controller)

        # Create Cameras
        self.camera_reader = MultiCameraWrapper(camera_kwargs, real_camera_serials, self.hand_camera_id, camera_views=camera_views)
        self.calibration_dict = load_calibration_info()
        self.camera_type_dict = (camera_type_dict if camera_serials is None else
                                 {serial: 0 if serial == self.hand_camera_id else 1 for serial in camera_serials})

        # # Reset Robot
        # if do_reset:
        #     self.reset()

    def move_up(self, steps=10, velocity=1.0):
        for i in range(steps):
            self.update_robot(
                np.array([0.0, 0.0, velocity, 0.0, 0.0, 0.0, 0.0]),
                action_space="cartesian_velocity",
                gripper_action_space="velocity",
                blocking=True,
            )

    def step(self, action):
        # Check Action
        assert len(action) == self.DoF

        # Update Robot
        action_info = self.update_robot(
            action,
            action_space=self.action_space,
            gripper_action_space=self.gripper_action_space,
        )

        # Return Action Info
        return action_info

    def reset_high(self):
        self._robot.update_joints(self.reset_joints_high, velocity=False, blocking=True)

    def reset(self, randomize=False):
        if randomize:
            noise = np.random.uniform(low=self.randomize_low, high=self.randomize_high)
        else:
            noise = None

        self._robot.update_gripper(0, velocity=False, blocking=True)
        self._robot.update_joints(self.reset_joints, velocity=False, blocking=True, cartesian_noise=noise)

    def update_robot(self, action, action_space="cartesian_velocity", gripper_action_space=None, blocking=False):
        action_info = self._robot.update_command(
            action,
            action_space=action_space,
            gripper_action_space=gripper_action_space,
            blocking=blocking
        )
        return action_info

    def create_action_dict(self, action):
        return self._robot.create_action_dict(action)

    def read_cameras(self):
        return self.camera_reader.read_cameras()

    def get_state(self):
        read_start = time_ms()
        state_dict, timestamp_dict = self._robot.get_robot_state()
        timestamp_dict["read_start"] = read_start
        timestamp_dict["read_end"] = time_ms()
        return state_dict, timestamp_dict

    def get_camera_extrinsics(self, state_dict):
        # Adjust gripper camere by current pose
        extrinsics = deepcopy(self.calibration_dict)
        for cam_id in self.calibration_dict:
            if not self.hand_camera_id or self.hand_camera_id not in cam_id:
                continue
            gripper_pose = state_dict["cartesian_position"]
            extrinsics[cam_id + "_gripper_offset"] = extrinsics[cam_id]
            extrinsics[cam_id] = change_pose_frame(extrinsics[cam_id], gripper_pose)
        return extrinsics

    def get_observation(self):
        obs_dict = {"timestamp": {}}

        # Robot State #
        state_dict, timestamp_dict = self.get_state()
        obs_dict["robot_state"] = state_dict
        obs_dict["timestamp"]["robot_state"] = timestamp_dict

        # Camera Readings #
        camera_obs, camera_timestamp = self.read_cameras()
        obs_dict.update(camera_obs)
        obs_dict["timestamp"]["cameras"] = camera_timestamp

        # Camera Info #
        obs_dict["camera_type"] = deepcopy(self.camera_type_dict)
        extrinsics = self.get_camera_extrinsics(state_dict)
        obs_dict["camera_extrinsics"] = extrinsics

        intrinsics = {}
        for cam in self.camera_reader.camera_dict.values():
            cam_intr_info = cam.get_intrinsics()
            for (full_cam_id, info) in cam_intr_info.items():
                intrinsics[full_cam_id] = info["cameraMatrix"]
        obs_dict["camera_intrinsics"] = intrinsics

        return obs_dict
