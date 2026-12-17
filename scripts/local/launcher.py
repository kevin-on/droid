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

LOCAL = Path(__file__).resolve().parent
SERVER = Path(os.environ.get("DROID_ROOT", LOCAL.parents[1])) / "scripts/server"
STATE = Path("/run/droid-nuc")
CPUSET = Path("/sys/fs/cgroup/cpuset")
PROC = Path("/proc")
WORKQUEUE = Path("/sys/devices/virtual/workqueue/cpumask")


def configuration(argv):
    parser = argparse.ArgumentParser(prog="launch.sh", description="Run selected robots on this NUC.")
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--control-config", type=Path, required=True)
    parser.add_argument("--robot-ids", type=int, nargs="+", help="Default: all robots in the NUC config")
    args = parser.parse_args(argv)
    host = json.loads(args.config.read_text())
    arms = {}
    for arm in host["robots"]:
        i = arm["robot_id"]
        if type(i) is not int or i < 0 or i in arms:
            parser.error(f"Expected unique non-negative robot IDs, got {i!r}")
        arms[i] = arm
    if args.robot_ids is not None:
        if len(set(args.robot_ids)) != len(args.robot_ids) or not set(args.robot_ids) <= arms.keys():
            parser.error(f"Select unique IDs from {sorted(arms)}")
        arms = {i: arms[i] for i in args.robot_ids}
    if not arms:
        parser.error("No robots configured")
    return arms, host["network_interface"], host["irq_cpu"], args.control_config.resolve()


def preflight(arms, irq_cpu):
    if any(p.is_dir() for p in CPUSET.iterdir()):
        sys.exit("Existing cpuset found. Leaving the host unchanged.")
    host_cpus = set()
    for span in (CPUSET / "cpuset.cpus").read_text().strip().split(","):
        ids = span.split("-")
        host_cpus.update(range(int(ids[0]), int(ids[-1]) + 1))
    general = host_cpus.copy()
    ports, ips, devices = set(), set(), set()
    for i, arm in arms.items():
        cpus = arm["cpus"]
        if (not cpus or any(type(cpu) is not int for cpu in cpus)
                or len(set(cpus)) != len(cpus) or not general.issuperset(cpus)):
            sys.exit(f"Invalid or overlapping CPUs for R{i}: {cpus}")
        general.difference_update(cpus)
        device = Path(arm["gripper_device"]).resolve()
        ip = arm["robot_ip"]
        for port in (arm["zerorpc_port"], arm["robot_port"], arm["gripper_port"]):
            if type(port) is not int or not 1 <= port <= 65535:
                sys.exit(f"Invalid port for R{i}: {port!r}")
            if port in ports:
                sys.exit(f"Duplicate port: {port}")
            ports.add(port)
        if ip in ips or device in devices:
            sys.exit(f"Duplicate arm IP or gripper device: {ip}, {device}")
        ips.add(ip)
        devices.add(device)
        if not device.is_char_device() or subprocess.run(["fuser", "-s", str(device)]).returncode == 0:
            sys.exit(f"Missing or busy: {device}")
    if not general:
        sys.exit("Reserve at least one CPU for general use")
    if type(irq_cpu) is not int or irq_cpu not in general:
        sys.exit("irq_cpu must be a general CPU")
    for line in subprocess.check_output(["ss", "-Htan"], text=True).splitlines():
        status, _, _, local, peer = line.split()[:5]
        if status != "TIME-WAIT" and (peer.rsplit(":", 1)[0] in ips or int(local.rsplit(":", 1)[1]) in ports):
            sys.exit("Already in use: " + line)
    # Moving a task between v1 cpusets resets its prior affinity.
    for task in PROC.glob("[0-9]*/task/[0-9]*"):
        if (task / "exe").exists():
            try:
                if os.sched_getaffinity(int(task.name)) != host_cpus:
                    sys.exit(f"Existing CPU pinning at {task}. Leaving it unchanged.")
            except ProcessLookupError:
                pass
    return {"general": sorted(general), **{f"r{i}": arm["cpus"] for i, arm in arms.items()}}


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


def cpu_mask(bits):
    # Linux prints affinity masks in comma-separated 32-bit words.
    words = [f"{(bits >> shift) & 0xffffffff:08x}" for shift in range(0, bits.bit_length(), 32)]
    return ",".join(reversed(words)).lstrip("0")


def isolate(groups, network_interface, irq_cpu):
    irqs = [p.parent for p in (PROC / "irq").glob("*/*") if p.name == network_interface]
    if len(irqs) != 1:
        sys.exit(f"Expected one IRQ for {network_interface}, found {len(irqs)}")
    ethernet = irqs[0]
    mask = sum(1 << cpu for cpu in groups["general"])
    general_mask = cpu_mask(mask)
    mems = (CPUSET / "cpuset.mems").read_text().strip()
    (STATE / "groups").write_text(" ".join(groups))
    (STATE / "restore").touch()
    for name, cpus in groups.items():
        group = CPUSET / f"{STATE.name}-{name}"
        group.mkdir()
        (group / "cpuset.mems").write_text(mems)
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
    change(PROC / "irq/default_smp_affinity", general_mask)
    change(WORKQUEUE, general_mask)
    for line in (PROC / "interrupts").read_text().splitlines():
        num = line.partition(":")[0].strip()
        if not num.isdigit():
            continue
        path = PROC / "irq" / num / "smp_affinity"
        if not path.exists():
            continue
        if path.parent == ethernet:
            change(path, cpu_mask(1 << irq_cpu))
        elif int(path.read_text().replace(",", ""), 16) & ~mask:
            try:
                change(path, general_mask)
            except OSError as error:
                if error.errno not in (errno.EIO, errno.EINVAL, errno.EPERM):
                    raise  # Managed IRQs cannot be moved.
    if (ethernet / "smp_affinity_list").read_text().strip() != str(irq_cpu):
        sys.exit(f"Failed to assign {network_interface} to CPU {irq_cpu}.")
    print(f"CPU sets: {groups} | {network_interface} IRQ {irq_cpu}")


def cleanup():
    # ExecStopPost runs after systemd stops the unit, including on partial startup.
    saved = STATE / "restore"
    if not saved.exists():
        return
    errors = []
    for name in (STATE / "groups").read_text().split():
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


def run(arms, network_interface, irq_cpu, control_config):
    from polymetis.utils.data_dir import BUILD_DIR

    user = pwd.getpwuid(int(os.environ["DROID_UID"]))
    supervisor = int(os.environ["DROID_SUPERVISOR"])
    groups = preflight(arms, irq_cpu)
    # Validate each server command as its actual user before changing the host.
    servers = {}
    for i, arm in arms.items():
        command = [
            "setpriv", f"--reuid={user.pw_uid}", f"--regid={user.pw_gid}", "--init-groups",
            "env", f"HOME={user.pw_dir}", sys.executable, "-u", SERVER / "run_server.py",
            "--control-config", control_config, "--robot-type", arm["robot_type"],
            "--zerorpc-port", str(arm["zerorpc_port"]), "--robot-port", str(arm["robot_port"]),
            "--gripper-port", str(arm["gripper_port"]),
        ]
        subprocess.run([*command, "--check-config"], check=True)
        servers[f"droid{i}"] = command
    isolate(groups, network_interface, irq_cpu)
    (STATE / "native").symlink_to(BUILD_DIR)
    children = {}
    for i, arm in arms.items():
        for exe in ("run_server", "franka_panda_client"):
            (STATE / f"r{i}-{exe}").symlink_to(LOCAL / "launch.sh")
        children[f"gripper{i}"] = start(f"gripper{i}", [
            SERVER / "launch_gripper.sh", sys.executable, arm["gripper_device"], str(arm["gripper_port"]),
            f"hydra.run.dir={STATE}/grip{i}",
        ])
        children[f"arm{i}"] = start(f"arm{i}", [
            SERVER / "launch_robot.sh", sys.executable, arm["robot_ip"], str(arm["robot_port"]), arm["robot_type"],
            f"server_exec={STATE}/r{i}-run_server",
            f"robot_client.executable_cfg.exec={STATE}/r{i}-franka_panda_client",
            f"hydra.run.dir={STATE}/arm{i}-hydra",
        ])
        print(f"Starting R{i} on {arm['robot_ip']} ...")
    for name, command in servers.items():
        children[name] = start(name, command)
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
    if mode == "run":
        config = configuration(args)
        if os.geteuid() != 0 or not os.environ.get("INVOCATION_ID"):
            sys.exit("Use launch.sh to start the systemd unit")
        run(*config)
    elif mode == "cleanup":
        if os.geteuid() != 0 or not os.environ.get("INVOCATION_ID"):
            sys.exit("Cleanup requires the systemd unit")
        cleanup()
    else:
        sys.exit(f"Unknown mode: {mode}")
