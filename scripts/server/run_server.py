import argparse
import json
import time

from droid.misc.control_config import load_control_config


def robot_config(profile):
    return dict(zerorpc_port=profile["robot_server_port"], robot_ip=profile["robot_ip"],
                robot_port=profile["robot_port"], gripper_comport=profile["gripper_device"],
                gripper_port=profile["gripper_port"])


def server_config():
    parser = argparse.ArgumentParser(description="Launch a DROID ZeroRPC server for one arm.")
    parser.add_argument("--robot-config", help="EXPO per-robot JSON shared by the workstation and NUC.")
    parser.add_argument("--zerorpc-port", "--port", type=int)
    parser.add_argument("--robot-ip")
    parser.add_argument("--robot-port", type=int)
    parser.add_argument("--gripper-comport", "--gripper-device")
    parser.add_argument("--gripper-port", type=int)
    parser.add_argument("--control-config", required=True, help="Shared DROID control JSON.")
    parser.add_argument("--robot-type", choices=("panda", "fr3"), default="panda")
    args = parser.parse_args()
    if args.robot_config:
        with open(args.robot_config) as file:
            config = robot_config(json.load(file))
    else:
        config = dict(zerorpc_port=4242, robot_ip="172.16.0.2", robot_port=50051,
                      gripper_comport="/dev/ttyUSB0", gripper_port=50052)
    for key in config:
        if getattr(args, key) is not None:
            config[key] = getattr(args, key)
    config["robot_type"] = args.robot_type
    config.update(load_control_config(args.control_config))
    return config


def serve(zerorpc_port, **config):
    import zerorpc
    from droid.franka.robot import FrankaRobot

    robot = FrankaRobot(**config)
    if robot.external_controllers:
        robot.launch_robot()
        for _ in range(2):
            state, stamp = robot.get_robot_state()
            timestamp = stamp["robot_timestamp_seconds"] + stamp["robot_timestamp_nanos"] / 1e9
            if len(state["joint_positions"]) != 7 or abs(time.time() - timestamp) > 1:
                raise RuntimeError("No fresh robot state")
            time.sleep(0.05)

    server = zerorpc.Server(robot, heartbeat=30)
    server.bind(f"tcp://0.0.0.0:{zerorpc_port}")
    if robot.external_controllers:
        print("Ready", flush=True)
    try:
        server.run()
    finally:
        if not robot.external_controllers:
            robot.kill_controller()


if __name__ == "__main__":
    serve(**server_config())
