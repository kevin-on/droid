"""Controller attachment and server routing without hardware or SDK imports."""
import ast
import json
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest

from droid.misc.control_config import DEFAULT_CONTROL, load_control_config
from scripts.server import run_server


ROOT = Path(__file__).resolve().parents[1]
EXPERIMENT = ROOT / "config/control/experiment.json"


@pytest.fixture
def controllers():
    connections, robot_types = [], []
    clock = [0.0]

    def sleep(seconds):
        clock[0] += seconds

    def interface(**kwargs):
        connections.append(kwargs)
        return SimpleNamespace(metadata=SimpleNamespace(max_width=0.085))

    path = ROOT / "droid/franka/robot.py"
    node = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef))
    namespace = dict(
        DEFAULT_CONTROL=DEFAULT_CONTROL,
        gevent=SimpleNamespace(sleep=sleep), time=SimpleNamespace(monotonic=lambda: clock[0]),
        RobotInterface=interface, GripperInterface=interface,
        RobotIKSolver=lambda **kwargs: robot_types.append(kwargs),
    )
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), "exec"), namespace)
    return SimpleNamespace(cls=namespace["FrankaRobot"], namespace=namespace,
                           connections=connections, robot_types=robot_types)


def test_two_arms_attach_to_configured_localhost_controllers(controllers):
    h = controllers
    first = h.cls(robot_port=50055, gripper_port=50054, **load_control_config(EXPERIMENT))
    second = h.cls(robot_port=50051, gripper_port=50052, robot_type="fr3")
    assert h.connections == [dict(ip_address="localhost", port=port) for port in (50055, 50054, 50051, 50052)]
    assert h.robot_types == [{"robot_type": "panda", "control_hz": 15}, {"robot_type": "fr3", "control_hz": 30}]
    assert first._max_gripper_width == second._max_gripper_width == 0.085
    assert not first._controller_not_loaded and not second._controller_not_loaded


def test_attach_retries_until_gripper_metadata_is_available(controllers):
    h = controllers
    attempts = []

    def gripper(**kwargs):
        attempts.append(kwargs)
        return SimpleNamespace() if len(attempts) < 3 else SimpleNamespace(metadata=SimpleNamespace(max_width=0.085))

    h.namespace["GripperInterface"] = gripper
    robot = h.cls(gripper_port=50054)
    assert attempts == [dict(ip_address="localhost", port=50054)] * 3
    assert robot._max_gripper_width == 0.085


def test_workstation_confirms_lazy_connection_with_read_only_state(monkeypatch):
    client = Mock(spec=["connect", "get_robot_state"])
    factory = Mock(return_value=client)
    monkeypatch.setitem(sys.modules, "zerorpc", SimpleNamespace(Client=factory))
    interface = runpy.run_path(str(ROOT / "droid/misc/server_interface.py"))["ServerInterface"]
    interface(ip_address="test-nuc", port=4243)
    factory.assert_called_once_with(heartbeat=30)
    assert client.mock_calls == [call.connect("tcp://test-nuc:4243"), call.get_robot_state()]
    client.get_robot_state.side_effect = RuntimeError("server unavailable")
    with pytest.raises(RuntimeError, match="server unavailable"):
        interface(ip_address="test-nuc", port=4243)


@pytest.mark.parametrize("port_option", ["--zerorpc-port", "--port"])
def test_server_routes_single_robot_cli(monkeypatch, port_option):
    monkeypatch.setattr(sys, "argv", ["run_server.py", port_option, "4243", "--robot-port", "50055",
                                    "--gripper-port", "50054", "--robot-type", "fr3",
                                    "--control-config", str(EXPERIMENT)])
    assert run_server.server_config() == dict(zerorpc_port=4243, robot_port=50055, gripper_port=50054,
                                             robot_type="fr3", **load_control_config(EXPERIMENT))


def test_server_requires_control_config_and_uses_default_ports(monkeypatch):
    monkeypatch.setattr(sys, "argv", ["run_server.py"])
    with pytest.raises(SystemExit):
        run_server.server_config()
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--control-config", str(EXPERIMENT)])
    assert run_server.server_config() == dict(zerorpc_port=4242, robot_port=50051, gripper_port=50052,
                                             robot_type="panda", **load_control_config(EXPERIMENT))


@pytest.mark.parametrize("invalid_read,joints,seconds", [(0, 7, 40), (1, 7, 40), (0, 6, 42)])
def test_server_checks_two_fresh_states_before_binding(monkeypatch, capsys, invalid_read, joints, seconds):
    robot, server = Mock(spec=["get_robot_state"]), Mock()
    factory = Mock(return_value=robot)
    monkeypatch.setitem(sys.modules, "droid.franka.robot", SimpleNamespace(FrankaRobot=factory))
    monkeypatch.setitem(sys.modules, "zerorpc", SimpleNamespace(Server=lambda *a, **kw: server))
    monkeypatch.setattr(run_server.time, "time", lambda: 42)
    monkeypatch.setattr(run_server.time, "sleep", lambda _: None)
    fresh = ({"joint_positions": [0] * 7}, dict(robot_timestamp_seconds=42, robot_timestamp_nanos=0))
    states = [fresh, fresh]
    states[invalid_read] = ({"joint_positions": [0] * joints},
                            dict(robot_timestamp_seconds=seconds, robot_timestamp_nanos=0))
    robot.get_robot_state.side_effect = states
    with pytest.raises(RuntimeError, match="fresh robot state"):
        run_server.serve(4243)
    server.bind.assert_not_called()
    assert capsys.readouterr().out == ""

    robot.get_robot_state.reset_mock(side_effect=True)
    robot.get_robot_state.return_value = fresh
    run_server.serve(4243, robot_port=50055, gripper_port=50054, robot_type="fr3")
    factory.assert_called_with(robot_port=50055, gripper_port=50054, robot_type="fr3")
    assert robot.get_robot_state.call_count == 2
    server.bind.assert_called_once_with("tcp://0.0.0.0:4243")
    server.run.assert_called_once_with()
    assert capsys.readouterr().out == "Ready\n"


def test_blocking_pose_and_gripper_use_experiment_controls(controllers):
    controllers.namespace.update(torch=SimpleNamespace(Tensor=np.asarray), np=np, euler_to_quat=Mock())
    robot = controllers.cls(**load_control_config(EXPERIMENT))
    arm = robot._robot = Mock()
    arm.get_joint_positions.return_value = np.zeros(7)
    arm._adaptive_time_to_go.return_value = 8
    arm.solve_inverse_kinematics.return_value = (np.ones(7), False)
    with pytest.raises(RuntimeError, match="Inverse kinematics failed"):
        robot.update_pose(np.zeros(6), blocking=True)
    arm.terminate_current_policy.assert_not_called()
    arm.move_to_joint_positions.assert_not_called()

    arm.solve_inverse_kinematics.return_value = (np.ones(7), True)
    robot.update_pose(np.zeros(6), blocking=True)
    arm.terminate_current_policy.assert_called_once_with(return_log=False)
    arm.move_to_joint_positions.assert_called_once()
    args, kwargs = arm.move_to_joint_positions.call_args
    np.testing.assert_array_equal(args[0], np.ones(7))
    assert kwargs == dict(time_to_go=4, blocking=True, return_log=False)
    arm.start_cartesian_impedance.assert_called_once_with()
    robot._gripper = Mock()
    robot._max_gripper_width = 0.08
    robot.update_gripper(0.5, velocity=False, blocking=True)
    robot._gripper.goto.assert_called_once_with(width=0.04, speed=0.05, force=0.1, blocking=True)


@pytest.mark.parametrize("kind,arguments,expected", [
    ("robot", ["172.16.0.3", "50051", model],
     [f"--config-path={ROOT}/config/{model}", "--config-name=launch_robot",
      "robot_client.executable_cfg.robot_ip=172.16.0.3", "port=50051"])
    for model in ("panda", "fr3")
] + [
    ("gripper", ["/dev/serial/by-id/with space", "50054"],
     ["gripper=robotiq_2f", "gripper.comport=/dev/serial/by-id/with space", "port=50054"]),
])
def test_launchers_use_supplied_environment_and_arguments(tmp_path, kind, arguments, expected):
    interpreter = tmp_path / "python"
    interpreter.symlink_to(sys.executable)
    (tmp_path / f"launch_{kind}.py").write_text("import json, sys; print(json.dumps(sys.argv[1:]))")
    result = subprocess.run(["bash", str(ROOT / f"scripts/server/launch_{kind}.sh"),
                             str(interpreter), *arguments], capture_output=True, text=True, check=True)
    assert json.loads(result.stdout) == expected
