"""Exercise the NUC session with temporary cpusets, IRQ files and fake processes."""
import json
import os
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from scripts.server import isolated, run_server


@pytest.fixture
def host(tmp_path, monkeypatch):
    for name in ("STATE", "CPUSET", "PROC"):
        folder = tmp_path / name.lower()
        folder.mkdir()
        monkeypatch.setattr(isolated, name, folder)
    monkeypatch.setattr(isolated, "WORKQUEUE", tmp_path / "workqueue")
    isolated.WORKQUEUE.write_text("ff")
    (isolated.CPUSET / "cpuset.cpus").write_text("0-7")
    (isolated.CPUSET / "cgroup.procs").write_text("")
    irq = isolated.PROC / "irq"
    (irq / "129/eno1").mkdir(parents=True)
    (irq / "130").mkdir()
    (irq / "129/smp_affinity_list").write_text("5")
    (irq / "129/smp_affinity").write_text("01")
    (irq / "130/smp_affinity").write_text("ff")
    (irq / "default_smp_affinity").write_text("ff")
    (isolated.PROC / "interrupts").write_text("129: eno1\n130: other\n")
    monkeypatch.setattr(isolated.subprocess, "check_output", lambda cmd, **kw: "" if cmd[0] == "ss" else "42")
    monkeypatch.setattr(isolated.subprocess, "run", lambda *a, **kw: SimpleNamespace(returncode=1))
    signals = []
    monkeypatch.setattr(isolated.os, "kill", lambda pid, sig: signals.append((pid, sig, isolated.WORKQUEUE.read_text())))
    return signals


def profiles(folder, *ids):
    args = ["--control-config", str(isolated.REPO / "config/control/experiment.json"), "--robot-config"]
    for i in ids:
        profile = folder / f"robot-{i}.json"
        profile.write_text(json.dumps(dict(robot_id=i, robot_server_port=4242 + i, robot_ip=f"172.16.0.{2 + i}",
                                           robot_port=50055 - i * 4, gripper_port=50054 - i * 2,
                                           gripper_device=("/dev/null", "/dev/zero")[i])))
        args.append(str(profile))
    return isolated.configuration(args)


@pytest.mark.parametrize("ids,cpus,mask", [
    ((0,), "0,1,3,4,5,7", "bb"), ((1,), "0,1,2,4,5,6", "77"), ((1, 0), "0,1,4,5", "33"),
])
def test_session_routes_by_robot_id_and_restores_irqs(host, tmp_path, monkeypatch, ids, cpus, mask):
    monkeypatch.setenv("DROID_UID", str(os.getuid()))
    monkeypatch.setenv("DROID_SUPERVISOR", "123")
    monkeypatch.setitem(sys.modules, "polymetis.utils.data_dir", SimpleNamespace(BUILD_DIR=str(tmp_path)))
    commands = {}
    monkeypatch.setattr(isolated, "start", lambda name, args: commands.setdefault(name, args))
    monkeypatch.setattr(isolated, "monitor", Mock())
    arms = profiles(tmp_path, *ids)
    isolated.run(arms)

    assert len(commands) == 3 * len(ids)
    assert (isolated.CPUSET / "state-general/cpuset.cpus").read_text() == cpus
    irq = isolated.PROC / "irq"
    assert (irq / "129/smp_affinity").read_text() == "20"
    assert (irq / "130/smp_affinity").read_text() == (irq / "default_smp_affinity").read_text() == mask
    assert isolated.WORKQUEUE.read_text() == mask
    for i in ids:
        assert (isolated.CPUSET / f"state-r{i}/cpuset.cpus").read_text() == ("2,6", "3,7")[i]
        assert commands[f"arm{i}"][2:5] == [f"172.16.0.{2 + i}", str(50055 - i * 4), "panda"]
        assert f"server_exec={isolated.STATE}/r{i}-run_server" in commands[f"arm{i}"]
        assert commands[f"gripper{i}"][2:4] == [arms[i]["gripper_comport"], str(50054 - i * 2)]
        rpc = commands[f"droid{i}"]
        assert rpc[0] == "setpriv" and json.loads(rpc[-1]) == arms[i]
        assert arms[i]["zerorpc_port"] == 4242 + i and arms[i]["ik_control_hz"] == 15
    # cgroup control files disappear when the group is removed on Linux.
    for group in isolated.CPUSET.glob("state-*"):
        for path in group.iterdir():
            path.unlink()
        (group / "cgroup.procs").write_text("")
    rmdir = Path.rmdir

    def remove(group):
        (group / "cgroup.procs").unlink()
        rmdir(group)

    monkeypatch.setattr(Path, "rmdir", remove)
    isolated.cleanup()
    assert not list(isolated.CPUSET.glob("state-*"))
    assert (irq / "129/smp_affinity").read_text() == "01"
    assert (irq / "130/smp_affinity").read_text() == (irq / "default_smp_affinity").read_text() == "ff"
    assert host == [(42, signal.SIGSTOP, "ff"), (42, signal.SIGCONT, "ff")]


def test_conflicts_abort_before_isolation(host, tmp_path, monkeypatch):
    with pytest.raises(SystemExit):
        profiles(tmp_path, 0, 0)
    arms = profiles(tmp_path, 0, 1)
    arms[1]["robot_port"] = arms[0]["gripper_port"]
    with pytest.raises(SystemExit, match="Duplicate port"):
        isolated.preflight(arms)
    monkeypatch.setattr(isolated.subprocess, "check_output", lambda *a, **kw: "LISTEN 0 1 0.0.0.0:4242 0.0.0.0:*")
    with pytest.raises(SystemExit, match="Already in use"):
        isolated.preflight(profiles(tmp_path, 0))
    assert not host and not list(isolated.STATE.iterdir())


def test_pinned_tasks_are_left_alone(host, tmp_path, monkeypatch):
    task = isolated.PROC / "42/task/42"
    task.mkdir(parents=True)
    (task / "exe").touch()
    monkeypatch.setattr(os, "sched_getaffinity", lambda _: {2, 6}, raising=False)
    with pytest.raises(SystemExit, match="Existing CPU pinning"):
        isolated.preflight(profiles(tmp_path, 1))
    assert not host and not list(isolated.STATE.iterdir())


def test_monitor_handles_r1_only_and_detects_child_exit(host, tmp_path, monkeypatch, capsys):
    arms = profiles(tmp_path, 1)
    (isolated.PROC / "123").mkdir()
    (isolated.PROC / "123/exe").touch()
    (isolated.PROC / "12/task/12").mkdir(parents=True)
    (isolated.PROC / "12/task/12/children").write_text("13")
    (isolated.PROC / "13").mkdir()
    client = isolated.PROC / "13/exe"
    client.touch()
    group = isolated.CPUSET / "state-r1"
    group.mkdir()
    (group / "cgroup.procs").write_text("10\n11\n")
    for pid, name in (("10", "run_server"), ("11", "franka_panda_cl")):
        (isolated.PROC / pid).mkdir()
        (isolated.PROC / pid / "comm").write_text(name)
    (isolated.STATE / "droid1").write_text("Ready\n")
    children = {"gripper1": Mock(pid=12, poll=Mock(return_value=None))}
    monkeypatch.setattr(isolated.time, "sleep", lambda _: client.unlink())
    with pytest.raises(SystemExit, match="R1 gripper client exited"):
        isolated.monitor(arms, children, 123)
    assert "Ready | R1 :4243" in capsys.readouterr().out
    with pytest.raises(SystemExit, match="Launcher exited"):
        isolated.monitor(arms, {}, 456)


def test_external_server_checks_fresh_state_before_binding(monkeypatch, capsys):
    robot, server = Mock(external_controllers=True), Mock()
    monkeypatch.setitem(sys.modules, "droid.franka.robot", SimpleNamespace(FrankaRobot=lambda **kw: robot))
    monkeypatch.setitem(sys.modules, "zerorpc", SimpleNamespace(Server=lambda *a, **kw: server))
    monkeypatch.setattr(run_server.time, "time", lambda: 42)
    monkeypatch.setattr(run_server.time, "sleep", lambda _: None)
    stamp = dict(robot_timestamp_seconds=40, robot_timestamp_nanos=0)
    robot.get_robot_state.return_value = ({"joint_positions": [0] * 7}, stamp)
    with pytest.raises(RuntimeError, match="fresh robot state"):
        run_server.serve(4243, external_controllers=True)
    server.bind.assert_not_called()
    stamp["robot_timestamp_seconds"] = 42
    run_server.serve(4243, external_controllers=True)
    server.bind.assert_called_once_with("tcp://0.0.0.0:4243")
    assert capsys.readouterr().out == "Ready\n"
    robot.kill_controller.assert_not_called()
