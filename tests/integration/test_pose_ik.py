"""Installed DROID/Polymetis IK compatibility, with all network access blocked."""
import socket
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


@pytest.fixture
def pair(monkeypatch):
    grpc = pytest.importorskip("grpc")

    def deny_connection(*args, **kwargs):
        raise AssertionError("Robot/network connections are forbidden in this test")

    for target, name in ((grpc, "insecure_channel"), (grpc, "secure_channel"),
                         (socket, "create_connection"), (socket.socket, "connect"),
                         (socket.socket, "connect_ex")):
        monkeypatch.setattr(target, name, deny_connection)

    torch = pytest.importorskip("torch")
    pytest.importorskip("polymetis")
    from droid.franka.robot import FrankaRobot
    from droid.misc.transformations import quat_to_euler
    from polymetis import RobotInterface
    from polymetis.utils.data_dir import get_full_path_to_urdf
    from torchcontrol.models import RobotModelPinocchio

    joints = torch.tensor([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])
    arm = RobotInterface.__new__(RobotInterface)
    arm.channel = SimpleNamespace(close=lambda: None)
    arm.robot_model = RobotModelPinocchio(
        get_full_path_to_urdf("franka_panda/panda_arm.urdf"), "panda_link8")
    arm.get_joint_positions = Mock(return_value=joints)
    arm.time_to_go_default = 1.0
    arm.is_running_policy = Mock(return_value=False)
    arm.move_to_joint_positions = Mock()
    arm.start_cartesian_impedance = Mock()
    robot = FrankaRobot(move_time_max=4)
    robot._robot = arm
    position, quaternion = arm.robot_model.forward_kinematics(joints)
    pose = np.r_[position.numpy(), quat_to_euler(quaternion.numpy())]
    return robot, arm, pose


def test_blocking_pose_uses_installed_ik_result_and_preserves_no_log_move(pair):
    robot, arm, pose = pair
    robot.update_pose(pose, blocking=True)

    arm.move_to_joint_positions.assert_called_once()
    args, kwargs = arm.move_to_joint_positions.call_args
    assert tuple(args[0].shape) == (7,)
    assert np.isfinite(args[0].numpy()).all()
    assert kwargs["blocking"] is True
    assert kwargs["return_log"] is False
    arm.start_cartesian_impedance.assert_called_once_with()


def test_failed_installed_ik_does_not_send_a_motion(pair):
    robot, arm, pose = pair
    pose[:3] = [100.0, 100.0, 100.0]
    with pytest.raises(RuntimeError, match="Inverse kinematics failed"):
        robot.update_pose(pose, blocking=True)
    arm.move_to_joint_positions.assert_not_called()
    arm.start_cartesian_impedance.assert_not_called()
