# EXPO-FT multi-robot integration

This fork contains the workstation camera code and the NUC robot server.
Use the same checkout revision on both machines. Each machine keeps its own
Python environment and hardware access.

## Shared robot configuration

EXPO's `configs/robots/robot-0.json` and `robot-1.json` define each robot.
Use the same JSON on the workstation and NUC. The NUC server reads these fields.

| Field | Purpose |
|---|---|
| `robot_server_port` | ZeroRPC listening port |
| `robot_ip` | Franka control-box IP |
| `robot_port` | Polymetis arm port |
| `gripper_port` | Polymetis gripper port |
| `gripper_device` | Stable gripper serial device path |
| `control_profile` | Existing `ronpo` or `khhung` control tuning |

The workstation also reads `robot_server_ip`, camera serials, capture settings,
reset joints, bounds and SpaceMouse configuration from this JSON. The NUC
ignores those workstation fields. EXPO passes the workstation settings into
`RobotEnv`; it does not send `control_profile` to the workstation environment.

Activate the intended Python environment and install this checkout there.
Then start the NUC server with the shared configuration.

```bash
python -m pip install --no-deps -e /path/to/droid
bash /path/to/droid/scripts/server/launch_server.sh \
  --robot-config /path/to/expo-ft/configs/robots/robot-0.json
```

`DROID_PYTHON` can select an absolute Python path instead of the active
`python`. The current NUC environment is `/home/iliad/kevin/envs/droid/bin/python`.
Its `launch_robot.py` and `launch_gripper.py` entry points are installed in the
same `bin` directory. Child launchers use the server's Python interpreter,
including when launched through sudo. They do not activate another Conda environment.

`DROID_SUDO_PASSWORD` is local environment configuration when sudo requires a
password. It is sent through stdin. Keep it out of robot JSON and Git.
The server can also use an existing local sudo policy. No password is needed
for `launch_controller=False` attachment.

Existing explicit CLI arguments remain available and override JSON values.
`--port` aliases `--zerorpc-port`, and `--gripper-device` aliases
`--gripper-comport`. Without a JSON, the previous standalone routing defaults
and `khhung` profile remain available.

## Control profiles and process ownership

The profiles preserve the existing control values.

| Profile | IK frequency | Maximum move time | Gripper speed | Gripper force |
|---|---|---|---|---|
| `ronpo` | 15 Hz | 4 s | 0.05 | 0.1 |
| `khhung` | 30 Hz | 10 s | 0.1 | 70.0 |

The EXPO robot JSONs select `ronpo` to match the existing NUC configuration.
The workstation `RobotEnv` default remains 30 Hz and EXPO's task configuration
continues to set the rollout frequency. These values are separate from
Polymetis's 1 kHz torque loop.

Starting the ZeroRPC server does not start robot controllers. A remote
`RobotEnv` normally starts them. `launch_controller=False` attaches to the
existing arm and gripper servers without resetting the robot.

Each `FrankaRobot` stops only the process groups it started. Externally started
controllers can be reused through attachment. The per-port output files,
cooperative startup waits, connection retries and 30-second ZeroRPC heartbeat
remain in place.

## Camera observations

Each environment selects its own camera serials, wrist camera and image views.
Capture resolution and FPS are configured per camera role. Missing selected
cameras fail before any device wrapper opens. Temporary blank cameras are no
longer supported.

`camera_views` selects the physical cameras and eyes required by the policy.
Background capture keeps the latest frame and enforces freshness after reset.
Recording and calibration stop and drain background reads before changing
camera mode. Cube snapshots copy fresh frames from the existing producer.
They do not open another camera or modify the policy's freshness requirement.

`varied_camera` is the DROID side-camera key. The `static_camera` alias remains
supported for existing EXPO task configurations.

The legacy DROID application can still obtain its machine settings through
`DROID_NUC_IP`, `DROID_ROBOT_IP`, `DROID_WORKSTATION_IP`, `DROID_ROBOT_SERIAL`,
`DROID_WRIST_CAMERA_SERIAL`, `DROID_SIDE_CAMERA_SERIAL` and
`DROID_SECOND_SIDE_CAMERA_SERIAL`. These variables are unnecessary for EXPO
fields supplied explicitly through the robot JSON.

## Hardware-free tests

Run the tests in an environment containing `pytest` and `numpy`.

```bash
python -m pytest -q tests
```

The tests replace RPC, SDK, robot and process operations. They cover shared
configuration, controller ownership, existing control profiles, camera
selection, freshness, snapshot copying and recording transitions. Launcher
checks use fake executables and temporary files.
