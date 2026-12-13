"""Existing control profiles used by the NUC deployments."""

PROFILES = {
    "ronpo": {
        "ik_control_hz": 15,
        "robot_env_control_hz": 10,
        "move_time_max": 4,
        "gripper_speed": 0.05,
        "gripper_force": 0.1,
    },
    "khhung": {
        "ik_control_hz": 30,
        "robot_env_control_hz": 30,
        "move_time_max": 10,
        "gripper_speed": 0.1,
        "gripper_force": 70.0,
    },
}
