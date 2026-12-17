"""Exercise the NUC session with temporary cpusets, IRQ files and fake processes."""
import json
import os
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import launcher


@pytest.fixture
def host(tmp_path, monkeypatch):
    for name in ("STATE", "CPUSET", "PROC"):
        folder = tmp_path / name.lower()
        folder.mkdir()
        monkeypatch.setattr(launcher, name, folder)
    monkeypatch.setattr(launcher, "WORKQUEUE", tmp_path / "workqueue")
    launcher.WORKQUEUE.write_text("ff")
    (launcher.CPUSET / "cpuset.cpus").write_text("0-7")
    (launcher.CPUSET / "cpuset.mems").write_text("0")
    (launcher.CPUSET / "cgroup.procs").write_text("")
    irq = launcher.PROC / "irq"
    (irq / "129/eno1").mkdir(parents=True)
    (irq / "130").mkdir()
    (irq / "129/smp_affinity_list").write_text("5")
    (irq / "129/smp_affinity").write_text("01")
    (irq / "130/smp_affinity").write_text("ff")
    (irq / "default_smp_affinity").write_text("ff")
    (launcher.PROC / "interrupts").write_text("129: eno1\n130: other\n")
    monkeypatch.setattr(launcher.subprocess, "check_output", lambda cmd, **kw: "" if cmd[0] == "ss" else "42")
    monkeypatch.setattr(launcher.subprocess, "run", lambda *a, **kw: SimpleNamespace(returncode=1))
    signals = []
    monkeypatch.setattr(launcher.os, "kill", lambda pid, sig: signals.append((pid, sig, launcher.WORKQUEUE.read_text())))
    return signals


def configuration(folder, *ids):
    host = json.loads((launcher.LOCAL / "nuc.json").read_text())
    for arm, device in zip(host["robots"], ("/dev/null", "/dev/zero")):
        arm["gripper_device"] = device
    profile = folder / "nuc.json"
    profile.write_text(json.dumps(host))
    args = ["--config", str(profile), "--control-config", "config/control/experiment.json"]
    if ids:
        args.extend(["--robot-ids", *map(str, ids)])
    return launcher.configuration(args)


@pytest.mark.parametrize("ids,cpus,mask", [
    ((0,), "0,1,3,4,5,7", "bb"), ((1,), "0,1,2,4,5,6", "77"), ((1, 0), "0,1,4,5", "33"),
])
def test_session_routes_by_robot_id_and_restores_irqs(host, tmp_path, monkeypatch, ids, cpus, mask):
    monkeypatch.setenv("DROID_UID", str(os.getuid()))
    monkeypatch.setenv("DROID_SUPERVISOR", "123")
    monkeypatch.setitem(sys.modules, "polymetis.utils.data_dir", SimpleNamespace(BUILD_DIR=str(tmp_path)))
    commands = {}
    monkeypatch.setattr(launcher, "start", lambda name, args: commands.setdefault(name, args))
    monkeypatch.setattr(launcher, "monitor", Mock())
    config = configuration(tmp_path, *ids)
    arms, _, _, control = config
    launcher.run(*config)

    assert len(commands) == 3 * len(ids)
    assert (launcher.CPUSET / "state-general/cpuset.cpus").read_text() == cpus
    irq = launcher.PROC / "irq"
    assert (irq / "129/smp_affinity").read_text() == "20"
    assert (irq / "130/smp_affinity").read_text() == (irq / "default_smp_affinity").read_text() == mask
    assert launcher.WORKQUEUE.read_text() == mask
    for i in ids:
        assert (launcher.CPUSET / f"state-r{i}/cpuset.cpus").read_text() == ("2,6", "3,7")[i]
        assert commands[f"arm{i}"][2:5] == [f"172.16.0.{2 + i}", str(50055 - i * 4), "panda"]
        assert f"server_exec={launcher.STATE}/r{i}-run_server" in commands[f"arm{i}"]
        assert commands[f"gripper{i}"][2:4] == [arms[i]["gripper_device"], str(50054 - i * 2)]
        rpc = commands[f"droid{i}"]
        assert rpc[0] == "setpriv"
        assert rpc[-11:] == [launcher.SERVER / "run_server.py", "--control-config", control,
                            "--robot-type", "panda", "--zerorpc-port", str(4242 + i),
                            "--robot-port", str(50055 - i * 4), "--gripper-port", str(50054 - i * 2)]
    # cgroup control files disappear when the group is removed on Linux.
    for group in launcher.CPUSET.glob("state-*"):
        for path in group.iterdir():
            path.unlink()
        (group / "cgroup.procs").write_text("")
    rmdir = Path.rmdir

    def remove(group):
        (group / "cgroup.procs").unlink()
        rmdir(group)

    monkeypatch.setattr(Path, "rmdir", remove)
    launcher.cleanup()
    assert not list(launcher.CPUSET.glob("state-*"))
    assert (irq / "129/smp_affinity").read_text() == "01"
    assert (irq / "130/smp_affinity").read_text() == (irq / "default_smp_affinity").read_text() == "ff"
    assert host == [(42, signal.SIGSTOP, "ff"), (42, signal.SIGCONT, "ff")]


def test_extra_robot_and_host_cpu_layout(host, tmp_path):
    arms, _, _, _ = configuration(tmp_path)
    arms[12] = dict(arms[0], robot_id=12, robot_ip="172.16.0.4", cpus=[8, 9], gripper_device="/dev/random",
                    robot_port=50061, gripper_port=50062, zerorpc_port=4254)
    (launcher.CPUSET / "cpuset.cpus").write_text("0-9,32")
    groups = launcher.preflight(arms, 4)
    assert groups == {"general": [0, 1, 4, 5, 32], "r0": [2, 6], "r1": [3, 7], "r12": [8, 9]}
    irq = launcher.PROC / "irq/129"
    (irq / "eno1").rename(irq / "eth2")
    (irq / "smp_affinity_list").write_text("4")
    launcher.isolate(groups, "eth2", 4)
    assert (irq / "smp_affinity").read_text() == "10"
    assert launcher.WORKQUEUE.read_text() == "1,00000033"
    assert (launcher.CPUSET / "state-r12/cpuset.cpus").read_text() == "8,9"


@pytest.mark.parametrize("cpus", [[2], [8], [5], []])
def test_invalid_cpu_assignment_aborts_before_isolation(host, tmp_path, cpus):
    arms, _, irq_cpu, _ = configuration(tmp_path)
    arms[1]["cpus"] = cpus
    with pytest.raises(SystemExit, match="CPU"):
        launcher.preflight(arms, irq_cpu)
    assert not host and not list(launcher.STATE.iterdir())


def test_conflicts_abort_before_isolation(host, tmp_path, monkeypatch):
    with pytest.raises(SystemExit):
        configuration(tmp_path, 0, 0)
    with pytest.raises(SystemExit):
        configuration(tmp_path, 12)
    arms, _, irq_cpu, _ = configuration(tmp_path)
    arms[1]["robot_port"] = arms[0]["gripper_port"]
    with pytest.raises(SystemExit, match="Duplicate port"):
        launcher.preflight(arms, irq_cpu)
    monkeypatch.setattr(launcher.subprocess, "check_output", lambda *a, **kw: "LISTEN 0 1 0.0.0.0:4242 0.0.0.0:*")
    with pytest.raises(SystemExit, match="Already in use"):
        launcher.preflight({0: arms[0]}, irq_cpu)
    assert not host and not list(launcher.STATE.iterdir())


def test_pinned_tasks_are_left_alone(host, tmp_path, monkeypatch):
    task = launcher.PROC / "42/task/42"
    task.mkdir(parents=True)
    (task / "exe").touch()
    monkeypatch.setattr(os, "sched_getaffinity", lambda _: {2, 6}, raising=False)
    with pytest.raises(SystemExit, match="Existing CPU pinning"):
        launcher.preflight(configuration(tmp_path, 1)[0], 5)
    assert not host and not list(launcher.STATE.iterdir())


def test_monitor_handles_r1_only_and_detects_child_exit(host, tmp_path, monkeypatch, capsys):
    arms = configuration(tmp_path, 1)[0]
    (launcher.PROC / "123").mkdir()
    (launcher.PROC / "123/exe").touch()
    (launcher.PROC / "12/task/12").mkdir(parents=True)
    (launcher.PROC / "12/task/12/children").write_text("13")
    (launcher.PROC / "13").mkdir()
    client = launcher.PROC / "13/exe"
    client.touch()
    group = launcher.CPUSET / "state-r1"
    group.mkdir()
    (group / "cgroup.procs").write_text("10\n11\n")
    for pid, name in (("10", "run_server"), ("11", "franka_panda_cl")):
        (launcher.PROC / pid).mkdir()
        (launcher.PROC / pid / "comm").write_text(name)
    (launcher.STATE / "droid1").write_text("Ready\n")
    children = {"gripper1": Mock(pid=12, poll=Mock(return_value=None))}
    monkeypatch.setattr(launcher.time, "sleep", lambda _: client.unlink())
    with pytest.raises(SystemExit, match="R1 gripper client exited"):
        launcher.monitor(arms, children, 123)
    assert "Ready | R1 :4243" in capsys.readouterr().out
    with pytest.raises(SystemExit, match="Launcher exited"):
        launcher.monitor(arms, {}, 456)
