"""Offline checks for the shared EXPO robot JSON and launcher environment."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from test_multi_robot import ROOT, load_control_config, load_definition


@pytest.mark.parametrize("filename,control", [
    ("default.json", dict(ik_control_hz=30, move_time_max=10, gripper_speed=0.1, gripper_force=70.0)),
    ("experiment.json", dict(ik_control_hz=15, move_time_max=4, gripper_speed=0.05, gripper_force=0.1)),
])
def test_server_reads_independent_robot_and_control_files(tmp_path, monkeypatch, filename, control):
    config = dict(robot_server_ip="172.16.0.1", robot_server_port=4243,
                  robot_ip="172.16.0.3", robot_port=50051, gripper_port=50052,
                  gripper_device="/dev/serial/by-id/gripper-B",
                  camera_serials=["21", "22"], reset_joints=[0] * 7)
    path = tmp_path / "robot-1.json"
    path.write_text(json.dumps(config))
    parse = load_definition("scripts/server/run_server.py", "server_config",
                            dict(argparse=argparse, json=json, load_control_config=load_control_config))
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--robot-config", str(path),
                                    "--control-config", str(ROOT / "config/control" / filename)])
    expected = dict(zerorpc_port=4243, robot_ip="172.16.0.3", robot_port=50051,
                    gripper_port=50052, gripper_comport="/dev/serial/by-id/gripper-B", **control)
    assert parse() == expected
    monkeypatch.setattr(sys, "argv", sys.argv + ["--robot-port", "50055"])
    assert parse() == dict(expected, robot_port=50055)


def test_server_requires_explicit_control_file(monkeypatch):
    parse = load_definition("scripts/server/run_server.py", "server_config",
                            dict(argparse=argparse, json=json, load_control_config=load_control_config))
    monkeypatch.setattr(sys, "argv", ["run_server.py"])
    with pytest.raises(SystemExit):
        parse()


def test_server_requires_hardware_routing_from_robot_json(tmp_path, monkeypatch):
    config = dict(robot_server_port=4243, robot_port=50051,
                  gripper_port=50052, gripper_device="/dev/B")
    path = tmp_path / "robot.json"
    path.write_text(json.dumps(config))
    parse = load_definition("scripts/server/run_server.py", "server_config",
                            dict(argparse=argparse, json=json, load_control_config=load_control_config))
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--robot-config", str(path),
                                    "--control-config", str(ROOT / "config/control/default.json")])
    with pytest.raises(KeyError, match="robot_ip"):
        parse()


@pytest.mark.parametrize("control", [
    dict(ik_control_hz=15, move_time_max=4, gripper_speed=0.05),
    dict(ik_control_hz=15, move_time_max=4, gripper_speed=0.05, gripper_force=0.1, unsupported=1),
])
def test_server_rejects_missing_or_unsupported_control_fields(tmp_path, monkeypatch, control):
    path = tmp_path / "control.json"
    path.write_text(json.dumps(control))
    parse = load_definition("scripts/server/run_server.py", "server_config",
                            dict(argparse=argparse, json=json, load_control_config=load_control_config))
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--control-config", str(path)])
    with pytest.raises(ValueError, match="Control config must contain exactly"):
        parse()


@pytest.mark.parametrize("script,entrypoint,args,expected", [
    ("scripts/server/launch_server.sh", "/run_server.py",
     ["--robot-config", "robot.json", "--control-config", "control.json"],
     ["--robot-config", "robot.json", "--control-config", "control.json"]),
    ("droid/franka/launch_robot.sh", "/launch_robot.py", ["172.16.0.3", "50051"],
     ["--config-path=" + str(ROOT / "config/panda"), "--config-name=launch_robot",
      "robot_client.executable_cfg.robot_ip=172.16.0.3", "port=50051"]),
])
def test_launchers_use_selected_python_and_forward_arguments(tmp_path, script, entrypoint, args, expected):
    python = tmp_path / "python"
    python.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\"\n")
    python.chmod(0o755)
    result = subprocess.run(["bash", str(ROOT / script), *args], check=True, text=True, capture_output=True,
                            env=dict(os.environ, DROID_PYTHON=str(python)))
    lines = result.stdout.splitlines()
    assert lines[0].endswith(entrypoint)
    assert lines[1:] == expected


def test_gripper_launcher_uses_server_interpreter_and_stable_device(tmp_path):
    python = tmp_path / "python"
    python.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\"\n")
    python.chmod(0o755)
    device = tmp_path / "gripper-device"
    device.touch()
    result = subprocess.run(["bash", str(ROOT / "droid/franka/launch_gripper.sh"),
                             str(device), "50054", str(python)], check=True, text=True, capture_output=True)
    assert result.stdout.splitlines() == [str(tmp_path / "launch_gripper.py"), "gripper=robotiq_2f",
                                          "gripper.comport=" + str(device), "port=50054"]
