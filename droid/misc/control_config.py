"""Shared high-level DROID control settings, separate from robot connections."""
import json
from pathlib import Path


CONTROL_KEYS = ("ik_control_hz", "move_time_max", "gripper_speed", "gripper_force")


def load_control_config(path):
    with open(path) as file:
        control = json.load(file)
    if set(control) != set(CONTROL_KEYS):
        raise ValueError("Control config must contain exactly: " + ", ".join(CONTROL_KEYS))
    return control


DEFAULT_CONTROL = load_control_config(Path(__file__).resolve().parents[2] / "config/control/default.json")
