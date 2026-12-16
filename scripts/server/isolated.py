"""NUC session started by launch.sh. systemd owns every process in the unit."""
import argparse
import errno
import json
import os
from pathlib import Path
import pwd
import signal
import subprocess
import sys
import time

from droid.misc.control_config import load_control_config
from scripts.server.run_server import robot_config, serve

REPO = Path(__file__).resolve().parents[2]
STATE = Path("/run/droid-nuc")
CPUSET = Path("/sys/fs/cgroup/cpuset")
PROC = Path("/proc")
WORKQUEUE = Path("/sys/devices/virtual/workqueue/cpumask")
ARM_CPUS = {0: (2, 6), 1: (3, 7)}


def configuration(argv):
    parser = argparse.ArgumentParser(prog="launch.sh", description="Run R0, R1 or both on the NUC.")
    parser.add_argument("--robot-config", nargs="+", required=True, type=Path)
    parser.add_argument("--control-config", required=True)
    parser.add_argument("--robot-type", choices=("panda", "fr3"), default="panda")
    args = parser.parse_args(argv)
    control = load_control_config(args.control_config)
    arms = {}
    for path in args.robot_config:
        profile = json.loads(path.read_text())
        i = profile["robot_id"]
        if type(i) is not int or i not in ARM_CPUS or i in arms:
            parser.error(f"{path}: expected a unique robot_id of 0 or 1")
        arms[i] = dict(robot_config(profile), robot_type=args.robot_type, **control)
    return arms


def preflight(arms):
    if any(p.is_dir() for p in CPUSET.iterdir()):
        sys.exit("Existing cpuset found. Leaving the host unchanged.")
    if (CPUSET / "cpuset.cpus").read_text().strip() != "0-7":
        sys.exit("Unexpected NUC CPU topology.")
    ports, ips, devices = set(), set(), set()
    for arm in arms.values():
        device = Path(arm["gripper_comport"]).resolve()
        ip = arm["robot_ip"]
        for port in (arm["zerorpc_port"], arm["robot_port"], arm["gripper_port"]):
            if port in ports:
                sys.exit(f"Duplicate port: {port}")
            ports.add(port)
        if ip in ips or device in devices:
            sys.exit(f"Duplicate arm IP or gripper device: {ip}, {device}")
        ips.add(ip)
        devices.add(device)
        if not device.is_char_device() or subprocess.run(["fuser", "-s", str(device)]).returncode == 0:
            sys.exit(f"Missing or busy: {device}")
    for line in subprocess.check_output(["ss", "-Htan"], text=True).splitlines():
        status, _, _, local, peer = line.split()[:5]
        if status != "TIME-WAIT" and (peer.rsplit(":", 1)[0] in ips or int(local.rsplit(":", 1)[1]) in ports):
            sys.exit("Already in use: " + line)
    # Moving a task between v1 cpusets resets its prior affinity.
    for task in PROC.glob("[0-9]*/task/[0-9]*"):
        if (task / "exe").exists():
            try:
                if len(os.sched_getaffinity(int(task.name))) != 8:
                    sys.exit(f"Existing CPU pinning at {task}. Leaving it unchanged.")
            except ProcessLookupError:
                pass


def move(pid, target):
    try:
        (target / "cgroup.procs").write_text(str(pid))
    except ProcessLookupError:
        pass  # Short-lived process exited during the scan.


def change(path, value):
    old = path.read_text().strip()
    if old != value:
        with (STATE / "restore").open("a") as log:
            print(path, old, file=log)
        path.write_text(value)


def isolate(arms):
    ethernet, = (PROC / "irq").glob("*/eno1")
    general = sorted(set(range(8)).difference(*(ARM_CPUS[i] for i in arms)))
    mask = sum(1 << cpu for cpu in general)
    groups = {"general": general, **{f"r{i}": ARM_CPUS[i] for i in arms}}
    (STATE / "restore").touch()
    for name, cpus in groups.items():
        group = CPUSET / f"{STATE.name}-{name}"
        group.mkdir()
        (group / "cpuset.mems").write_text("0")
        (group / "cpuset.cpus").write_text(",".join(map(str, cpus)))
        (group / "cpuset.cpu_exclusive").write_text("1")
    # Move userspace, including init, so future children inherit general.
    for _ in range(3):
        for pid in (CPUSET / "cgroup.procs").read_text().split():
            if (PROC / pid / "exe").exists():
                move(pid, CPUSET / f"{STATE.name}-general")

    irqbal = int(subprocess.check_output(["systemctl", "show", "-p", "MainPID", "--value", "irqbalance"]))
    if irqbal:
        (STATE / "restore").write_text(f"irqbalance {irqbal}\n")
        os.kill(irqbal, signal.SIGSTOP)
    change(PROC / "irq/default_smp_affinity", f"{mask:x}")
    change(WORKQUEUE, f"{mask:x}")
    for line in (PROC / "interrupts").read_text().splitlines():
        num = line.partition(":")[0].strip()
        if not num.isdigit():
            continue
        path = PROC / "irq" / num / "smp_affinity"
        if not path.exists():
            continue
        if path.parent == ethernet.parent:
            change(path, "20")  # eno1 on CPU 5
        elif int(path.read_text(), 16) & ~mask:
            try:
                change(path, f"{mask:x}")
            except OSError as error:
                if error.errno not in (errno.EIO, errno.EINVAL, errno.EPERM):
                    raise  # Managed IRQs cannot be moved.
    if (ethernet.parent / "smp_affinity_list").read_text().strip() != "5":
        sys.exit("Failed to assign eno1 to CPU 5.")
    print(f"CPU sets: {groups} | eno1 IRQ 5")


def cleanup():
    # ExecStopPost runs after systemd stops the unit, including on partial startup.
    saved = STATE / "restore"
    if not saved.exists():
        return
    errors = []
    for name in ("r0", "r1", "general"):
        group = CPUSET / f"{STATE.name}-{name}"
        if not group.exists():
            continue
        try:
            for _ in range(10):
                for pid in (group / "cgroup.procs").read_text().split():
                    move(pid, CPUSET)
                try:
                    group.rmdir()
                    break
                except OSError as error:
                    if error.errno != errno.EBUSY:
                        raise
                    time.sleep(0.05)
            if group.exists():
                errors.append(str(group))
        except OSError as error:
            errors.append(str(error))
    for line in reversed(saved.read_text().splitlines()):
        path, value = line.split()
        try:
            if path == "irqbalance":
                os.kill(int(value), signal.SIGCONT)
            elif Path(path).read_text().strip() != value:
                Path(path).write_text(value)
        except OSError as error:
            errors.append(f"{path}: {error}")
    if errors:
        sys.exit("Cleanup incomplete: " + ", ".join(errors))
    print("CPU sets removed. IRQ settings restored.")


def start(name, args):
    with (STATE / name).open("wb") as log:
        return subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                start_new_session=True)


def run(arms):
    from polymetis.utils.data_dir import BUILD_DIR

    user = pwd.getpwuid(int(os.environ["DROID_UID"]))
    supervisor = int(os.environ["DROID_SUPERVISOR"])
    preflight(arms)
    isolate(arms)
    (STATE / "native").symlink_to(BUILD_DIR)
    children = {}
    launchers = REPO / "droid/franka"
    for i, arm in arms.items():
        for exe in ("run_server", "franka_panda_client"):
            (STATE / f"r{i}-{exe}").symlink_to(REPO / "scripts/server/launch.sh")
        children[f"gripper{i}"] = start(f"gripper{i}", [
            launchers / "launch_gripper.sh", sys.executable, arm["gripper_comport"], str(arm["gripper_port"]),
            f"hydra.run.dir={STATE}/grip{i}",
        ])
        children[f"arm{i}"] = start(f"arm{i}", [
            launchers / "launch_robot.sh", sys.executable, arm["robot_ip"], str(arm["robot_port"]), arm["robot_type"],
            f"server_exec={STATE}/r{i}-run_server",
            f"robot_client.executable_cfg.exec={STATE}/r{i}-franka_panda_client",
            f"hydra.run.dir={STATE}/arm{i}-hydra",
        ])
        print(f"Starting R{i} on {arm['robot_ip']} ...")
    for i, arm in arms.items():
        children[f"droid{i}"] = start(f"droid{i}", [
            "setpriv", f"--reuid={user.pw_uid}", f"--regid={user.pw_gid}", "--init-groups",
            "env", f"HOME={user.pw_dir}", sys.executable, "-u", "-m", "scripts.server.isolated", "serve",
            json.dumps(arm),
        ])
    monitor(arms, children, supervisor)


def monitor(arms, children, supervisor):
    deadline = time.monotonic() + 45
    ready = False
    while True:
        if not (PROC / str(supervisor) / "exe").exists():
            sys.exit("Launcher exited. Stopping the session.")
        for name, child in children.items():
            if child.poll() is not None:
                print((STATE / name).read_text(errors="replace")[-1400:])
                sys.exit(f"{name} exited. Stopping the session.")
        if not ready:
            if time.monotonic() > deadline:
                for name in children:
                    print(name, (STATE / name).read_text(errors="replace")[-360:])
                sys.exit("Robot startup timed out.")
            if not all(b"Ready" in (STATE / f"droid{i}").read_bytes().splitlines() for i in arms):
                time.sleep(0.25)
                continue
        for i in arms:
            # Polymetis forks the serial client. The gRPC parent can outlive it.
            pid = str(children[f"gripper{i}"].pid)
            clients = (PROC / pid / "task" / pid / "children").read_text().split()
            if not any((PROC / child / "exe").exists() for child in clients):
                sys.exit(f"R{i} gripper client exited. Stopping the session.")
            group = CPUSET / f"{STATE.name}-r{i}"
            names = {(PROC / pid / "comm").read_text().strip()
                     for pid in (group / "cgroup.procs").read_text().split()}
            if not {"run_server", "franka_panda_cl"} <= names:
                sys.exit("Controller cpuset mismatch: " + group.name)
        if not ready:
            endpoints = " | ".join(f"R{i} :{arm['zerorpc_port']}" for i, arm in arms.items())
            print(f"Ready | {endpoints} | Ctrl+C to stop and restore CPU settings.")
            ready = True
        time.sleep(1)


if __name__ == "__main__":
    mode, *args = sys.argv[1:]
    if mode == "serve":
        serve(**json.loads(args[0]), external_controllers=True)
    elif mode == "run":
        arms = configuration(args)
        if os.geteuid() != 0 or not os.environ.get("INVOCATION_ID"):
            sys.exit("Use launch.sh to start the systemd unit")
        run(arms)
    elif mode == "cleanup":
        if os.geteuid() != 0 or not os.environ.get("INVOCATION_ID"):
            sys.exit("Cleanup requires the systemd unit")
        cleanup()
    else:
        sys.exit(f"Unknown mode: {mode}")
