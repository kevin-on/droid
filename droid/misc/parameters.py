import os
from cv2 import aruco

# Robot Params #
nuc_ip = os.environ.get("DROID_NUC_IP", "127.0.0.1")
robot_ip = os.environ.get("DROID_ROBOT_IP", "172.16.0.2")
laptop_ip = os.environ.get("DROID_WORKSTATION_IP", "")
sudo_password = os.environ.get("DROID_SUDO_PASSWORD", "")
robot_type = "panda"
robot_serial_number = os.environ.get("DROID_ROBOT_SERIAL", "")

# Camera ID's #
hand_camera_id = os.environ.get("DROID_WRIST_CAMERA_SERIAL", "")
varied_camera_1_id = os.environ.get("DROID_SIDE_CAMERA_SERIAL", "")
varied_camera_2_id = os.environ.get("DROID_SECOND_SIDE_CAMERA_SERIAL", "")

# Charuco Board Params #
CHARUCOBOARD_ROWCOUNT = 9
CHARUCOBOARD_COLCOUNT = 14
CHARUCOBOARD_CHECKER_SIZE = 0.020
CHARUCOBOARD_MARKER_SIZE = 0.016
ARUCO_DICT = aruco.Dictionary_get(aruco.DICT_5X5_100)

# Ubuntu Pro Token (RT PATCH) #
ubuntu_pro_token = os.environ.get("UBUNTU_PRO_TOKEN", "")

# Code Version [DONT CHANGE] #
droid_version = "1.3"

