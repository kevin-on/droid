"""Controller routing and ownership without hardware, sudo, or SDK imports."""
import ast
import io
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from droid.misc.control_config import DEFAULT_CONTROL, load_control_config


ROOT = Path(__file__).resolve().parents[1]
EXPERIMENT = ROOT / "config/control/experiment.json"


@pytest.fixture
def controllers():
    processes, stops, connections, logs, robot_types = [], [], [], [], []
    clock = [0.0]

    class Process:
        def __init__(self, command, **kwargs):
            assert kwargs["start_new_session"]
            assert kwargs["stderr"] == subprocess.STDOUT
            self.command = command
            self.pid = 100 + len(processes)
            self.stdin = io.StringIO()
            self.returncode = None
            self.group_alive = True
            processes.append(self)

        def poll(self):
            return self.returncode

    def stop(command, **kwargs):
        assert command[:5] == ["sudo", "-S", "kill", "-TERM", "--"]
        assert kwargs["check"]
        stops.append(command[-1])
        process = next(p for p in processes if p.pid == -int(command[-1]))
        process.returncode = 0
        process.group_alive = False

    def probe_group(pid, sig):
        assert sig == 0
        if not next(p for p in processes if p.pid == pid).group_alive:
            raise ProcessLookupError
        raise PermissionError  # The controller runs as root.

    def sleep(seconds):
        clock[0] += seconds

    def open_log(path, mode):
        assert mode == "ab"
        logs.append(path)
        return io.BytesIO()

    def interface(**kwargs):
        connections.append(kwargs)
        return SimpleNamespace(metadata=SimpleNamespace(max_width=0.085))

    path = ROOT / "droid/franka/robot.py"
    node = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef))
    namespace = dict(
        __file__=str(path), os=SimpleNamespace(path=os.path, killpg=probe_group), sys=sys,
        open=open_log, DEFAULT_CONTROL=DEFAULT_CONTROL,
        subprocess=SimpleNamespace(Popen=Process, run=stop, PIPE=subprocess.PIPE, STDOUT=subprocess.STDOUT),
        gevent=SimpleNamespace(sleep=sleep), time=SimpleNamespace(monotonic=lambda: clock[0]),
        sudo_password="local-secret", RobotInterface=interface, GripperInterface=interface,
        RobotIKSolver=lambda **kwargs: robot_types.append(kwargs),
    )
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), "exec"), namespace)
    return SimpleNamespace(cls=namespace["FrankaRobot"], namespace=namespace, processes=processes,
                           stops=stops, connections=connections, logs=logs, robot_types=robot_types)


def test_two_arms_start_and_stop_only_their_own_controllers(controllers):
    h = controllers
    first = h.cls("172.16.0.2", 50055, "/dev/serial/by-id/first", 50054, **load_control_config(EXPERIMENT))
    second = h.cls("172.16.0.3", 50051, "/dev/serial/by-id/second", 50052, "fr3")
    assert not h.processes
    first.launch_controller()
    second.launch_controller()
    first.launch_robot()
    second.launch_robot()
    assert [c["port"] for c in h.connections] == [50055, 50054, 50051, 50052]
    assert h.robot_types == [{"robot_type": "panda", "control_hz": 15}, {"robot_type": "fr3", "control_hz": 30}]
    assert h.processes[0].command[-4:] == [sys.executable, "172.16.0.2", "50055", "panda"]
    assert h.processes[2].command[-4:] == [sys.executable, "172.16.0.3", "50051", "fr3"]
    assert h.processes[3].command[-3:] == [sys.executable, "/dev/serial/by-id/second", "50052"]
    assert len(set(h.logs)) == 4
    assert all("local-secret" not in " ".join(p.command) for p in h.processes)
    second.kill_controller()
    second.kill_controller()
    assert h.stops == ["-103", "-102"]
    assert all(p.poll() is None for p in h.processes[:2])


def test_launcher_exited_but_its_child_group_is_alive(controllers):
    robot = controllers.cls()
    robot.launch_controller()
    arm, gripper = controllers.processes
    arm.returncode = 1
    gripper.returncode = 0
    gripper.group_alive = False
    robot.kill_controller()
    assert controllers.stops == ["-100"]
    assert not arm.group_alive and not robot._controller_processes


def test_nuc_owned_controllers_survive_ws_reconnect(controllers):
    robot = controllers.cls(external_controllers=True)
    robot.get_robot_state = Mock()
    robot.launch_robot()
    robot.launch_controller()
    robot.launch_robot()
    with pytest.raises(RuntimeError, match="NUC launcher"):
        robot.kill_controller()
    assert len(controllers.connections) == 2
    assert not controllers.processes and not controllers.stops


def test_partial_start_rolls_back_only_owned_process(controllers):
    h = controllers
    popen = h.namespace["subprocess"].Popen

    def fail_gripper(*args, **kwargs):
        if h.processes:
            raise OSError("gripper launcher failed")
        return popen(*args, **kwargs)

    h.namespace["subprocess"].Popen = fail_gripper
    robot = h.cls()
    with pytest.raises(OSError, match="gripper launcher"):
        robot.launch_controller()
    assert h.stops == ["-100"] and not robot._controller_processes


def test_failed_stop_retains_process_for_retry(controllers):
    h = controllers
    robot = h.cls()
    robot.launch_controller()
    stop = h.namespace["subprocess"].run

    def fail(*args, **kwargs):
        raise subprocess.CalledProcessError(1, args[0])

    h.namespace["subprocess"].run = fail
    with pytest.raises(subprocess.CalledProcessError):
        robot.kill_controller()
    assert len(robot._controller_processes) == 2
    h.namespace["subprocess"].run = stop
    robot.kill_controller()
    assert h.stops == ["-101", "-100"]


def test_attach_retries_until_gripper_metadata_is_available(controllers):
    h = controllers
    attempts = []

    def gripper(**kwargs):
        attempts.append(kwargs)
        return SimpleNamespace() if len(attempts) < 3 else SimpleNamespace(metadata=SimpleNamespace(max_width=0.085))

    h.namespace["GripperInterface"] = gripper
    robot = h.cls(gripper_port=50054)
    robot.launch_robot()
    assert attempts == [dict(ip_address="localhost", port=50054)] * 3
    assert robot._max_gripper_width == 0.085
    assert not h.processes


def test_server_routes_cli_and_cleans_up_on_exit(monkeypatch):
    events = []

    class Robot:
        external_controllers = False

        def __init__(self, **kwargs):
            events.append(kwargs)

        def kill_controller(self):
            events.append("stop")

    class Server:
        def __init__(self, robot, **kwargs):
            assert kwargs == {"heartbeat": 30}

        def bind(self, endpoint):
            events.append(endpoint)

        def run(self):
            raise RuntimeError("finished")

    monkeypatch.setitem(sys.modules, "zerorpc", SimpleNamespace(Server=Server))
    monkeypatch.setitem(sys.modules, "droid.franka.robot", SimpleNamespace(FrankaRobot=Robot))
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--zerorpc-port", "4243", "--robot-ip", "172.16.0.3",
                                    "--robot-port", "50051", "--gripper-port", "50052",
                                    "--gripper-comport", "/dev/serial/by-id/second", "--robot-type", "fr3",
                                    "--control-config", str(EXPERIMENT)])
    with pytest.raises(RuntimeError, match="finished"):
        runpy.run_path(str(ROOT / "scripts/server/run_server.py"), run_name="__main__")
    assert events == [dict(robot_ip="172.16.0.3", robot_port=50051, gripper_port=50052,
                           gripper_comport="/dev/serial/by-id/second", robot_type="fr3", **load_control_config(EXPERIMENT)),
                      "tcp://0.0.0.0:4243", "stop"]


def test_server_reads_shared_profile_with_cli_overrides(tmp_path, monkeypatch):
    profile = tmp_path / "robot.json"
    profile.write_text(json.dumps(dict(robot_server_port=4243, robot_ip="172.16.0.3", robot_port=50055,
                                       gripper_device="/dev/serial/by-id/right", gripper_port=50054, bounds=[])))
    monkeypatch.setitem(sys.modules, "zerorpc", SimpleNamespace())
    monkeypatch.setitem(sys.modules, "droid.franka.robot", SimpleNamespace(FrankaRobot=None))
    parse = runpy.run_path(str(ROOT / "scripts/server/run_server.py"))["server_config"]
    args = ["run_server.py", "--robot-config", str(profile)]
    monkeypatch.setattr(sys, "argv", args)
    with pytest.raises(SystemExit):
        parse()
    args.extend(["--control-config", str(EXPERIMENT), "--robot-port", "50051"])
    assert parse() == dict(zerorpc_port=4243, robot_ip="172.16.0.3", robot_port=50051, robot_type="panda",
                           gripper_comport="/dev/serial/by-id/right", gripper_port=50054,
                           ik_control_hz=15, move_time_max=4, gripper_speed=0.05, gripper_force=0.1)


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
    result = subprocess.run(["bash", str(ROOT / f"droid/franka/launch_{kind}.sh"),
                             str(interpreter), *arguments], capture_output=True, text=True, check=True)
    assert json.loads(result.stdout) == expected
