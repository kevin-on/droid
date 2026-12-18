#!/bin/bash
# Run on the NUC from a dedicated ssh -t pane. Ctrl+C stops this session.
set -eo pipefail
unit=droid-two-robots
state=/run/$unit
cpus=/sys/fs/cgroup/cpuset

# Hydra starts the two native executables via session-local symlinks.
case "${0##*/}" in
    r[01]-run_server|r[01]-franka_panda_client)
        name=${0##*/}
        echo "$$" > "$cpus/$unit-${name%%-*}/cgroup.procs"
        exec "$state/native/${name#*-}" "$@"
        ;;
esac
self=$(readlink -f "$0")

case "${1:-}" in
    supervise)
        [[ $EUID == 0 ]] || exit 1
        shift
        python=$1
        uid=$2
        shift 2
        exec 9<"$self"
        flock -n 9 || { echo "Launcher already running."; exit 1; }
        if systemctl is-active --quiet "$unit"; then
            echo "Session already running."
            exit 1
        fi
        stop_session() {
            trap '' INT HUP TERM
            systemctl stop "$unit" || true
            wait "$runner" || true
            exit
        }
        trap stop_session INT HUP TERM
        setsid systemd-run --unit="$unit" --wait --pipe --collect \
            --setenv=DROID_PYTHON="$python" --setenv=DROID_UID="$uid" \
            --setenv=CONDA_PREFIX="$(dirname "$(dirname "$python")")" \
            --setenv=PATH="$(dirname "$python"):$PATH" \
            -p WorkingDirectory="$PWD" -p RuntimeDirectory="$unit" -p TimeoutStopSec=15s \
            -p "ExecStopPost=$self cleanup" "$self" run "$@" </dev/null 9>&- &
        runner=$!
        wait "$runner"
        exit
        ;;
    run|cleanup)
        [[ $EUID == 0 && -n ${INVOCATION_ID:-} ]] || exit 1
        mode=$1
        shift
        ;;
    *)
        python=$(command -v "${DROID_PYTHON:-python}")
        if (( EUID != 0 )); then
            if [[ -n ${DROID_SUDO_PASSWORD:-} ]]; then
                printf '%s\n' "$DROID_SUDO_PASSWORD" | sudo -S -p '' -v
            else
                sudo -v
            fi
        fi
        exec sudo -n "$self" supervise "$python" "$(id -u)" "$@"
        ;;
esac

exec "$DROID_PYTHON" -u - "$mode" "$self" "$state" "$cpus" "$@" <<'PY'
import argparse
import errno
import os
import json
import pwd
import signal
import subprocess as sp
import sys
import time
from pathlib import Path

mode, script, state, root = sys.argv[1], *map(Path, sys.argv[2:5])
repo = script.resolve().parents[2]
normal, r0, r1 = [root / (state.name + '-' + tag) for tag in ('general', 'r0', 'r1')]
saved = state / 'restore'
python = os.environ['DROID_PYTHON']


def configuration():
    parser = argparse.ArgumentParser(description='Run R0 or R0 and R1 with NUC CPU isolation.')
    parser.add_argument('--robot-config', required=True, nargs='+', metavar='CONFIG', help='R0, optionally followed by R1')
    parser.add_argument('--control-config', required=True)
    args = parser.parse_args(sys.argv[5:])
    if len(args.robot_config) not in (1, 2):
        parser.error('Expected R0 or R0 followed by R1')
    from droid.misc.control_config import load_control_config
    control = load_control_config(args.control_config)
    arms = []
    for path in args.robot_config:
        robot = json.loads(Path(path).read_text())
        arms.append((robot['robot_server_port'], robot['robot_ip'], robot['robot_port'],
                     robot['gripper_port'], Path(robot['gripper_device'])))
    return arms, control


def change(path, value):
    old = path.read_text().strip()
    if old == value:
        return
    with saved.open('a') as f:
        print(path, old, file=f)
    path.write_text(value)


def move(pid, target):
    try:
        (target / 'cgroup.procs').write_text(str(pid))
    except ProcessLookupError:
        pass  # A short-lived process exited during the scan.


def cleanup():
    if not saved.exists():
        return
    errors = []
    for group in (r0, r1, normal):
        if not group.exists():
            continue
        try:
            for _ in range(10):
                for pid in (group / 'cgroup.procs').read_text().split():
                    move(pid, root)
                try:
                    group.rmdir()
                    break
                except OSError as e:
                    if e.errno != errno.EBUSY:
                        raise
                    time.sleep(.05)
            if group.exists():
                errors.append(str(group))
        except OSError as e:
            errors.append(str(e))
    for line in reversed(saved.read_text().splitlines()):
        path, value = line.split()
        try:
            if path == 'irqbalance':
                os.kill(int(value), signal.SIGCONT)
            elif Path(path).read_text().strip() != value:
                Path(path).write_text(value)
        except OSError as e:
            errors.append(f'{path}: {e}')
    if errors:
        sys.exit('Cleanup incomplete: ' + ', '.join(errors))
    print('CPU sets removed. IRQ settings restored.')


def preflight():
    if any(g.is_dir() for g in root.iterdir()):
        sys.exit('Existing cpuset found. Leaving the host unchanged.')
    if (root / 'cpuset.cpus').read_text().strip() != '0-7':
        sys.exit('Unexpected NUC CPU topology.')
    sockets = sp.check_output(['ss', '-Htan'], text=True).splitlines()
    for port, ip, arm, grip, dev in arms:
        for line in sockets:
            status, _, _, local, peer = line.split()[:5]
            if status != 'TIME-WAIT' and (peer.startswith(ip + ':') or
                    int(local.rsplit(':', 1)[1]) in (port, arm, grip)):
                sys.exit('Already in use: ' + line)
        if not dev.is_char_device() or sp.run(['fuser', '-s', str(dev)]).returncode == 0:
            sys.exit(f'Missing or busy: {dev}')
    # Moving a task to another v1 cpuset resets its prior affinity.
    for task in Path('/proc').glob('[0-9]*/task/[0-9]*'):
        if (task / 'exe').exists():
            try:
                if len(os.sched_getaffinity(int(task.name))) != 8:
                    sys.exit(f'Existing CPU pinning at {task}. Leaving it unchanged.')
            except ProcessLookupError:
                pass


def cpu_layout(count):
    if count == 1:
        return {normal: '0-1,3-5,7', r0: '2,6'}, 'bb'
    if count == 2:
        return {normal: '0-1,4-5', r0: '2,6', r1: '3,7'}, '33'
    raise ValueError('Expected one or two robots')


def isolate():
    groups, general_mask = cpu_layout(len(arms))
    ethernet, = Path('/proc/irq').glob('*/eno1')
    saved.touch()
    for group, mask in groups.items():
        group.mkdir()
        (group / 'cpuset.mems').write_text('0')
        (group / 'cpuset.cpus').write_text(mask)
        (group / 'cpuset.cpu_exclusive').write_text('1')
    # Move userspace, including init and sshd, so later children inherit general.
    # Kernel threads stay in the root cpuset.
    for _ in range(3):
        for pid in (root / 'cgroup.procs').read_text().split():
            if Path('/proc', pid, 'exe').exists():
                move(pid, normal)
    irqbal = int(sp.check_output(['systemctl', 'show', '-p', 'MainPID', '--value', 'irqbalance']))
    if irqbal:
        saved.write_text(f'irqbalance {irqbal}\n')
        os.kill(irqbal, signal.SIGSTOP)
    change(Path('/proc/irq/default_smp_affinity'), general_mask)
    change(Path('/sys/devices/virtual/workqueue/cpumask'), general_mask)
    for line in Path('/proc/interrupts').read_text().splitlines():
        num = line.split(':')[0].strip()
        if not num.isdigit():
            continue
        irq = Path('/proc/irq', num)
        mask = irq / 'smp_affinity'
        if not mask.exists():
            continue
        if irq == ethernet.parent:
            change(mask, '20')  # CPU 5
        elif int(mask.read_text(), 16) & ~int(general_mask, 16):
            try:
                change(mask, general_mask)
            except OSError as e:
                if e.errno not in (errno.EIO, errno.EINVAL, errno.EPERM):
                    raise  # Managed IRQs cannot be moved.
    if (ethernet.parent / 'smp_affinity_list').read_text().strip() != '5':
        sys.exit('Failed to assign eno1 to CPU 5.')
    print('CPU sets:', ' | '.join(f'{g.name} {cpus}' for g, cpus in groups.items()), '| eno1 IRQ 5')

# Each server attaches once. The systemd unit owns the controllers;
# RPC clients must not restart or stop them independently.
serve = """
import json, sys, time, zerorpc
from droid.franka.robot import FrankaRobot

class ManagedRobot(FrankaRobot):
    def launch_controller(self):
        self.get_robot_state()

    def kill_controller(self):
        raise RuntimeError('Use Ctrl+C in the isolated launcher.')

    def launch_robot(self):
        if not hasattr(self, '_robot'):
            super().launch_robot()

port, config = sys.argv[1:]
robot = ManagedRobot(**json.loads(config))
robot.launch_robot()
for _ in range(2):
    state, stamp = robot.get_robot_state()
    if len(state['joint_positions']) != 7 or abs(time.time() - stamp['robot_timestamp_seconds'] - stamp['robot_timestamp_nanos'] / 1e9) > 1:
        raise RuntimeError('No fresh robot state')
    time.sleep(.05)
server = zerorpc.Server(robot, heartbeat=30)
server.bind('tcp://0.0.0.0:' + port)
print('Ready', flush=True)
server.run()
"""

children = {}


def start(name, args):
    with (state / name).open('wb') as log:
        children[name] = sp.Popen(args, stdout=log, stderr=sp.STDOUT,
                                  stdin=sp.DEVNULL, start_new_session=True)


def check():
    for name, child in children.items():
        if child.poll() is not None:
            print((state / name).read_text(errors='replace')[-1400:])
            sys.exit(f'{name} exited. Stopping the session.')


def run():
    global arms
    sys.path.insert(0, str(repo))
    os.environ['PYTHONPATH'] = str(repo)
    arms, control = configuration()
    from polymetis.utils.data_dir import BUILD_DIR
    user = pwd.getpwuid(int(os.environ['DROID_UID']))
    preflight()
    isolate()
    (state / 'native').symlink_to(BUILD_DIR)
    for i, (port, ip, arm, grip, dev) in enumerate(arms):
        for exe in ('run_server', 'franka_panda_client'):
            (state / f'r{i}-{exe}').symlink_to(script)
        start(f'gripper{i}', [python, str(Path(python).parent / 'launch_gripper.py'), 'gripper=robotiq_2f',
              f'gripper.comport={dev}', f'port={grip}',
              f'hydra.run.dir={state}/grip{i}'])
        start(f'arm{i}', [python, str(Path(python).parent / 'launch_robot.py'),
               f'--config-path={repo}/config/panda', '--config-name=launch_robot',
               f'robot_client.executable_cfg.robot_ip={ip}', f'port={arm}',
               f'server_exec={state}/r{i}-run_server',
               f'robot_client.executable_cfg.exec={state}/r{i}-franka_panda_client',
               f'hydra.run.dir={state}/arm{i}-hydra'])
        print(f'Starting R{i} on {ip} ...')
    for i, (port, ip, arm, grip, dev) in enumerate(arms):
        config = dict(robot_ip=ip, robot_port=arm, gripper_comport=str(dev),
                      gripper_port=grip, **control)
        start(f'droid{i}', ['setpriv', f'--reuid={user.pw_uid}', f'--regid={user.pw_gid}', '--init-groups',
              'env', f'HOME={user.pw_dir}', python, '-u', '-c', serve, str(port), json.dumps(config)])

    deadline = time.monotonic() + 45
    while True:
        check()
        if all((state / f'droid{i}').read_bytes().endswith(b'Ready\n') for i in range(len(arms))):
            break
        if time.monotonic() > deadline:
            for name in children:
                print(name, (state / name).read_text(errors='replace')[-360:])
            sys.exit('Robot startup timed out.')
        time.sleep(.25)
    for g in (r0, r1)[:len(arms)]:
        names = {Path('/proc', pid, 'comm').read_text().strip()
                 for pid in (g / 'cgroup.procs').read_text().split()}
        if not {'run_server', 'franka_panda_cl'} <= names:
            sys.exit('Controller cpuset mismatch: ' + g.name)
    ports = ' | '.join(f'R{i} :{arm[0]}' for i, arm in enumerate(arms))
    print(f'Ready | {ports} | Ctrl+C to stop and restore CPU settings.')
    while True:
        check()
        time.sleep(1)


if mode == 'cleanup':
    cleanup()
elif mode == 'run':
    try:
        run()
    except KeyboardInterrupt:
        print('Stopping robot session...')
else:
    sys.exit('Unknown mode')
PY
