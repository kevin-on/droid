import argparse
import json

import zerorpc

from droid.franka.robot import FrankaRobot
from droid.misc.control_config import PROFILES


def server_config():
    parser = argparse.ArgumentParser(description="Launch a DROID ZeroRPC server for one arm.")
    parser.add_argument("--robot-config", help="EXPO per-robot JSON shared by the workstation and NUC.")
    parser.add_argument("--zerorpc-port", "--port", type=int)
    parser.add_argument("--robot-ip")
    parser.add_argument("--robot-port", type=int)
    parser.add_argument("--gripper-comport", "--gripper-device")
    parser.add_argument("--gripper-port", type=int)
    parser.add_argument("--control-profile", choices=tuple(PROFILES))
    args = parser.parse_args()
    if args.robot_config:
        with open(args.robot_config) as file:
            robot = json.load(file)
        config = dict(zerorpc_port=robot["robot_server_port"], robot_ip=robot["robot_ip"],
                      robot_port=robot["robot_port"], gripper_comport=robot["gripper_device"],
                      gripper_port=robot["gripper_port"], control_profile=robot["control_profile"])
    else:
        config = dict(zerorpc_port=4242, robot_ip="172.16.0.2", robot_port=50051,
                      gripper_comport="/dev/ttyUSB0", gripper_port=50052, control_profile="khhung")
    for key in config:
        if getattr(args, key) is not None:
            config[key] = getattr(args, key)
    PROFILES[config["control_profile"]]
    return config


if __name__ == "__main__":
    config = server_config()
    port = config.pop("zerorpc_port")
    robot_client = FrankaRobot(**config)
    server = zerorpc.Server(robot_client, heartbeat=30)
    server.bind(f"tcp://0.0.0.0:{port}")
    print(f"server -> tcp://0.0.0.0:{port} | robot_ip={config['robot_ip']} "
          f"ctrl_port={config['robot_port']} gripper={config['gripper_comport']}:{config['gripper_port']} "
          f"control_profile={config['control_profile']}", flush=True)
    try:
        server.run()
    finally:
        robot_client.kill_controller()
