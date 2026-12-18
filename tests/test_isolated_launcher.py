"""Exercise launcher configuration and command construction without hardware."""
import argparse
import ast
import json
import os
from pathlib import Path
import pwd
import sys
from types import SimpleNamespace

import pytest

from test_multi_robot import ROOT, load_control_config


SOURCE = (ROOT / "scripts/server/launch_two_robots_isolated.sh").read_text().split("<<'PY'\n", 1)[1].rsplit("\nPY", 1)[0]


def definition(name, namespace):
    node = next(node for node in ast.parse(SOURCE).body if isinstance(node, ast.FunctionDef) and node.name == name)
    exec(compile(ast.Module(body=[node], type_ignores=[]), "isolated-launcher", "exec"), namespace)
    return namespace[name]


@pytest.mark.parametrize('count', [1, 2])
def test_launches_use_shared_configs_and_session_owned_native_processes(tmp_path, monkeypatch, count):
    robots = [dict(robot_server_port=4242 + i, robot_ip=f"172.16.0.{2 + i}",
                   robot_port=50055 - 4 * i, gripper_port=50054 - 2 * i,
                   gripper_device=f"/dev/serial/by-id/gripper-{i}") for i in range(count)]
    paths = [tmp_path / f"robot-{i}.json" for i in range(count)]
    for path, robot in zip(paths, robots):
        path.write_text(json.dumps(robot))
    control_path = ROOT / "config/control/experiment.json"
    monkeypatch.setattr(sys, "argv", ["-", "run", "script", "state", "cpuset", "--robot-config",
                                    *map(str, paths), "--control-config", str(control_path)])
    monkeypatch.setitem(sys.modules, "droid.misc.control_config", SimpleNamespace(load_control_config=load_control_config))
    monkeypatch.setitem(sys.modules, "polymetis.utils.data_dir", SimpleNamespace(BUILD_DIR=str(tmp_path / "build")))
    monkeypatch.setenv("DROID_UID", str(os.getuid()))
    monkeypatch.setenv("PYTHONPATH", "")
    monkeypatch.setattr(sys, "path", list(sys.path))
    state = tmp_path / "runtime"
    state.mkdir()
    commands = {}

    class CommandsBuilt(Exception):
        pass

    def check():
        raise CommandsBuilt

    namespace = dict(argparse=argparse, json=json, os=os, pwd=pwd, sys=sys, Path=Path,
                     repo=ROOT, state=state, script=ROOT / "scripts/server/launch_two_robots_isolated.sh",
                     python="/environment/bin/python", preflight=lambda: None, isolate=lambda: None,
                     start=lambda name, args: commands.setdefault(name, args), check=check,
                     serve="server-code", time=SimpleNamespace(monotonic=lambda: 0))
    definition("configuration", namespace)
    run = definition("run", namespace)
    with pytest.raises(CommandsBuilt):
        run()
    assert set(commands) == {f'{kind}{i}' for i in range(count) for kind in ('arm', 'gripper', 'droid')}
    assert Path(os.readlink(state / "native")) == tmp_path / "build"
    for i, robot in enumerate(robots):
        arm = commands[f"arm{i}"]
        assert arm[:4] == ["/environment/bin/python", "/environment/bin/launch_robot.py",
                           f"--config-path={ROOT}/config/panda", "--config-name=launch_robot"]
        assert f"robot_client.executable_cfg.robot_ip={robot['robot_ip']}" in arm
        assert f"port={robot['robot_port']}" in arm
        assert f"server_exec={state}/r{i}-run_server" in arm
        assert f"robot_client.executable_cfg.exec={state}/r{i}-franka_panda_client" in arm
        assert Path(os.readlink(state / f"r{i}-run_server")) == namespace["script"]
        assert f"gripper.comport={robot['gripper_device']}" in commands[f"gripper{i}"]
        rpc = commands[f"droid{i}"]
        assert rpc[-2] == str(robot["robot_server_port"])
        assert json.loads(rpc[-1]) == dict(robot_ip=robot["robot_ip"], robot_port=robot["robot_port"],
                                           gripper_comport=robot["gripper_device"],
                                           gripper_port=robot["gripper_port"], **load_control_config(control_path))


def test_cpu_layout():
    layout = definition('cpu_layout', dict(normal='general', r0='r0', r1='r1'))
    assert layout(1) == ({'general': '0-1,3-5,7', 'r0': '2,6'}, 'bb')
    assert layout(2) == ({'general': '0-1,4-5', 'r0': '2,6', 'r1': '3,7'}, '33')
    with pytest.raises(ValueError):
        layout(3)


def test_cleanup_restores_saved_settings_in_reverse_order(tmp_path):
    irq = tmp_path / "irq"
    irq.write_text("33")
    saved = tmp_path / "restore"
    saved.write_text(f"irqbalance 123\n{irq} ff\n")
    events = []
    namespace = dict(saved=saved, r0=tmp_path / "r0", r1=tmp_path / "r1", normal=tmp_path / "general",
                     Path=Path, os=SimpleNamespace(kill=lambda pid, sig: events.append((pid, sig, irq.read_text()))),
                     signal=SimpleNamespace(SIGCONT=18), sys=sys)
    definition("cleanup", namespace)()
    assert irq.read_text() == "ff"
    assert events == [(123, 18, "ff")]
