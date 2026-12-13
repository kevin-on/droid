import argparse

import zerorpc

from droid.franka.robot import FrankaRobot

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run one arm's DROID server.")
    parser.add_argument("--zerorpc-port", type=int, default=4242)
    parser.add_argument("--robot-ip", default="172.16.0.2")
    parser.add_argument("--robot-port", type=int, default=50051)
    parser.add_argument("--gripper-comport", default="/dev/ttyUSB0")
    parser.add_argument("--gripper-port", type=int, default=50052)
    parser.add_argument("--robot-type", choices=("panda", "fr3"), default="panda")
    args = parser.parse_args()
    robot_client = FrankaRobot(
        robot_ip=args.robot_ip, robot_port=args.robot_port,
        gripper_comport=args.gripper_comport, gripper_port=args.gripper_port,
        robot_type=args.robot_type,
    )
    s = zerorpc.Server(robot_client, heartbeat=30)
    s.bind(f"tcp://0.0.0.0:{args.zerorpc_port}")
    try:
        s.run()
    finally:
        robot_client.kill_controller()
