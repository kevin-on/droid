import argparse
import time

from droid.misc.control_config import load_control_config


def server_config():
    parser = argparse.ArgumentParser(description="Serve one arm using running localhost controllers.")
    parser.add_argument("--zerorpc-port", "--port", type=int, default=4242)
    parser.add_argument("--robot-port", type=int, default=50051)
    parser.add_argument("--gripper-port", type=int, default=50052)
    parser.add_argument("--robot-type", choices=("panda", "fr3"), default="panda")
    parser.add_argument("--control-config", required=True, help="Shared DROID control JSON.")
    parser.add_argument("--check-config", action="store_true", help="Validate settings and exit before connecting.")
    config = vars(parser.parse_args())
    config.update(load_control_config(config.pop("control_config")))
    if config.pop("check_config"):
        parser.exit()
    return config


def serve(zerorpc_port, **config):
    import zerorpc
    from droid.franka.robot import FrankaRobot

    robot = FrankaRobot(**config)
    for _ in range(2):
        state, stamp = robot.get_robot_state()
        timestamp = stamp["robot_timestamp_seconds"] + stamp["robot_timestamp_nanos"] / 1e9
        if len(state["joint_positions"]) != 7 or abs(time.time() - timestamp) > 1:
            raise RuntimeError("No fresh robot state")
        time.sleep(0.05)

    server = zerorpc.Server(robot, heartbeat=30)
    server.bind(f"tcp://0.0.0.0:{zerorpc_port}")
    print("Ready", flush=True)
    server.run()


if __name__ == "__main__":
    serve(**server_config())
