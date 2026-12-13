"""Offline checks for the shared EXPO robot JSON and launcher environment."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from test_multi_robot import PROFILES, ROOT, load_definition


def test_server_reads_shared_robot_json_and_explicit_cli_overrides(tmp_path, monkeypatch):
    config = dict(robot_server_ip="172.16.0.1", robot_server_port=4243,
                  robot_ip="172.16.0.3", robot_port=50051, gripper_port=50052,
                  gripper_device="/dev/serial/by-id/gripper-B", control_profile="ronpo",
                  camera_serials=["21", "22"], reset_joints=[0] * 7)
    path = tmp_path / "robot-1.json"
    path.write_text(json.dumps(config))
    parse = load_definition("scripts/server/run_server.py", "server_config",
                            dict(argparse=argparse, json=json, PROFILES=PROFILES))
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--robot-config", str(path)])
    expected = dict(zerorpc_port=4243, robot_ip="172.16.0.3", robot_port=50051,
                    gripper_port=50052, gripper_comport="/dev/serial/by-id/gripper-B", control_profile="ronpo")
    assert parse() == expected
    monkeypatch.setattr(sys, "argv", sys.argv + ["--robot-port", "50055", "--control-profile", "khhung"])
    assert parse() == dict(expected, robot_port=50055, control_profile="khhung")


def test_server_requires_routing_and_valid_profile_from_json(tmp_path, monkeypatch):
    config = dict(robot_server_port=4243, robot_ip="172.16.0.3", robot_port=50051,
                  gripper_port=50052, gripper_device="/dev/B", control_profile="unsupported")
    path = tmp_path / "robot.json"
    path.write_text(json.dumps(config))
    parse = load_definition("scripts/server/run_server.py", "server_config",
                            dict(argparse=argparse, json=json, PROFILES=PROFILES))
    monkeypatch.setattr(sys, "argv", ["run_server.py", "--robot-config", str(path)])
    with pytest.raises(KeyError, match="unsupported"):
        parse()
    del config["robot_ip"]
    path.write_text(json.dumps(config))
    with pytest.raises(KeyError, match="robot_ip"):
        parse()


@pytest.mark.parametrize("script,entrypoint,args,expected", [
    ("scripts/server/launch_server.sh", "/run_server.py", ["--robot-config", "robot.json"],
     ["--robot-config", "robot.json"]),
    ("droid/franka/launch_robot.sh", "/launch_robot.py", ["172.16.0.3", "50051"],
     ["robot_client=franka_hardware", "robot_client.executable_cfg.robot_ip=172.16.0.3", "port=50051"]),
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
