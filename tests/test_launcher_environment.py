"""Launch scripts restore the selected Python environment without loading hardware SDKs."""
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("script", ["scripts/server/launch_server.sh", "droid/franka/launch_robot.sh",
                                    "droid/franka/launch_gripper.sh"])
@pytest.mark.parametrize("inherited_prefix", [None, "/another/environment"])
def test_launchers_restore_selected_interpreter_prefix(tmp_path, script, inherited_prefix):
    launcher = tmp_path / script
    launcher.parent.mkdir(parents=True)
    launcher.write_text((ROOT / script).read_text())
    (tmp_path / "config/panda").mkdir(parents=True)
    python = tmp_path / "selected/bin/python"
    python.parent.mkdir(parents=True)
    # Execute the prefix query with this interpreter, then record the final
    # entrypoint invocation instead of importing any robot or server code.
    python.write_text(f"#!{sys.executable}\n" + """
import json, os, sys
if sys.argv[1] == "-c":
    exec(sys.argv[2])
else:
    print(json.dumps({"args": sys.argv[1:], "prefix": os.environ.get("CONDA_PREFIX")}))
""")
    python.chmod(0o755)
    env = os.environ.copy()
    if inherited_prefix is None:
        env.pop("CONDA_PREFIX", None)
    else:
        env["CONDA_PREFIX"] = inherited_prefix

    if script == "scripts/server/launch_server.sh":
        env["DROID_PYTHON"] = str(python)
        args = ["--control-config", "settings.json"]
        expected = [str(launcher.with_name("run_server.py")), *args]
    elif script == "droid/franka/launch_robot.sh":
        env["DROID_PYTHON"] = "/unused/python"
        args = ["172.16.0.3", "50055", str(python)]
        expected = [str(python.with_name("launch_robot.py")),
                    f"--config-path={tmp_path}/config/panda", "--config-name=launch_robot",
                    "robot_client.executable_cfg.robot_ip=172.16.0.3", "port=50055"]
    elif script == "droid/franka/launch_gripper.sh":
        env["DROID_PYTHON"] = "/unused/python"
        device = tmp_path / "fake-gripper"
        device.touch()
        args = [str(device), "50054", str(python)]
        expected = [str(python.with_name("launch_gripper.py")), "gripper=robotiq_2f",
                    f"gripper.comport={device}", "port=50054"]
    else:
        raise ValueError(script)

    result = subprocess.run(["/bin/bash", str(launcher), *args], env=env,
                            check=True, capture_output=True, text=True)
    assert json.loads(result.stdout) == {"args": expected, "prefix": sys.prefix}
