"""Joint-update ordering with fake controllers; no robot or Polymetis import."""
from threading import Event, Thread
from types import SimpleNamespace

import numpy as np
import pytest

from test_multi_robot import DEFAULT_CONTROL, load_definition


class RpcError(Exception):
    pass


def robot_class(callbacks):
    return load_definition("droid/franka/robot.py", "FrankaRobot", dict(
        DEFAULT_CONTROL=DEFAULT_CONTROL, torch=SimpleNamespace(Tensor=np.asarray),
        time=SimpleNamespace(time=lambda: 0),
        grpc=SimpleNamespace(RpcError=RpcError), run_threaded_command=callbacks.append,
    ))


@pytest.mark.parametrize("running", [False, True])
def test_blocking_update_waits_for_move_completion_before_impedance(running):
    events, errors = [], []
    stop_entered, stop_complete, move_entered, move_complete, done = (Event() for _ in range(5))

    def terminate_current_policy(*, return_log):
        assert return_log is False
        events.append("stop started")
        stop_entered.set()
        assert stop_complete.wait(2)
        events.append("stop completed")

    def move_to_joint_positions(command, *, time_to_go, blocking, return_log):
        np.testing.assert_array_equal(command, np.arange(7))
        assert time_to_go == 2.5
        assert blocking is True and return_log is False
        events.append("move started")
        move_entered.set()
        assert move_complete.wait(2)
        events.append("move completed")

    robot = robot_class([])()
    robot._robot = SimpleNamespace(
        is_running_policy=lambda: running,
        terminate_current_policy=terminate_current_policy,
        move_to_joint_positions=move_to_joint_positions,
        start_cartesian_impedance=lambda: events.append("impedance"),
    )
    robot.adaptive_time_to_go = lambda _: 2.5

    def update():
        try:
            robot.update_joints(np.arange(7), blocking=True)
        except BaseException as error:
            errors.append(error)
        finally:
            done.set()

    thread = Thread(target=update)
    thread.start()
    try:
        if running:
            assert stop_entered.wait(2)
            assert not move_entered.is_set() and not done.is_set()
            stop_complete.set()
        assert move_entered.wait(2)
        assert "impedance" not in events and not done.is_set()
    finally:
        stop_complete.set()
        move_complete.set()
        thread.join(2)
    assert not thread.is_alive() and not errors
    expected = ["move started", "move completed", "impedance"]
    if running:
        expected = ["stop started", "stop completed"] + expected
    assert events == expected


def test_blocking_move_rpc_error_preserves_impedance_restart():
    events = []

    def move(*args, **kwargs):
        assert kwargs["blocking"] is True and kwargs["return_log"] is False
        events.append("move")
        raise RpcError("move failed")

    robot = robot_class([])()
    robot._robot = SimpleNamespace(
        is_running_policy=lambda: False, move_to_joint_positions=move,
        start_cartesian_impedance=lambda: events.append("impedance"),
    )
    robot.adaptive_time_to_go = lambda _: 2.5
    robot.update_joints(np.zeros(7), blocking=True)
    assert events == ["move", "impedance"]


def test_stop_rpc_error_still_propagates_before_move():
    events = []

    def stop(*, return_log):
        assert return_log is False
        events.append("stop")
        raise RpcError("stop failed")

    robot = robot_class([])()
    robot._robot = SimpleNamespace(
        is_running_policy=lambda: True, terminate_current_policy=stop,
        start_cartesian_impedance=lambda: events.append("impedance"),
    )
    with pytest.raises(RpcError, match="stop failed"):
        robot.update_joints(np.zeros(7), blocking=True)
    assert events == ["stop"]


@pytest.mark.parametrize("running", [False, True])
def test_nonblocking_update_keeps_background_target_update(running):
    events, callbacks, commands = [], [], []
    state = {"running": running}

    def start_impedance():
        events.append("impedance")
        state["running"] = True

    def update_target(command):
        events.append("target")
        commands.append(command)

    robot = robot_class(callbacks)()
    robot._controller_not_loaded = False
    robot._robot = SimpleNamespace(
        is_running_policy=lambda: state["running"],
        start_cartesian_impedance=start_impedance,
        update_desired_joint_positions=update_target,
    )
    robot.update_joints(np.arange(7), blocking=False)
    assert len(callbacks) == 1 and not events
    callbacks[0]()
    expected = ["target"]
    if not running:
        expected.insert(0, "impedance")
    assert events == expected
    np.testing.assert_array_equal(commands[0], np.arange(7))
    assert robot._controller_not_loaded is False
