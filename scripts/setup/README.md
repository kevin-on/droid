# Overview

The scripts in this directory can be run to setup the NUC and laptop for the DROID project. Before running these scripts the following steps need to be accomplished:

* Install Ubuntu 22.04
* Setup Free Ubuntu Pro Account 
* Complete system parameters file 

# Install latest Ubuntu 

The following [tutorial](https://ubuntu.com/tutorials/install-ubuntu-desktop#1-overview) demonstrates how to install Ubuntu 22.04 on your machine.

# Setup Ubuntu Pro Account

Register an Ubuntu Pro account [here](https://ubuntu.com/pro). Note your Ubuntu Pro token from your Ubuntu Pro dashboard which will be viewable once you have created an account and logged in.

# Complete parameters
You will need to add the IP parameters, robot type, robot serial number, Ubuntu Pro token and Charuco board paramerers in the [parameters.py](https://github.com/droid-dataset/droid/blob/main/droid/misc/parameters.py) file.

The NUC Compose stack runs the robot controller, gripper controller and RPC server as separate services using the same image. It uses `ROBOT_IP`, `ROBOT_TYPE` and `config/control/default.json`. Set `GRIPPER_DEVICE` to override `/dev/ttyUSB0`. The RPC server connects to the running controllers; laptop clients do not start or stop them. See the [Docker guide](../../docs/software-setup/docker.md#testingvalidating-entire-setup) for commands.

# NUC Setup

Run `sudo ./nuc_setup.sh`. This script accomplishes the following steps:

* Ensure all dependent submodules are pulled locally
* Installs Docker
* Installs realtime kernel and sets to default
* Disables CPU frequency scaling and sets CPU governor to performance
* Builds the shared NUC image
* Sets a static IP
* Runs the robot controller, gripper controller and RPC server with a restart policy for system boot


# Laptop Setup  

Run `sudo ./laptop_setup.sh`. This script accomplishes the following steps:

* Ensure all dependent submodules are pulled locally
* Installs Docker
* Installs and configures nvidia container toolkit
* Installs APK on Oculus device
* Builds docker container for user client
* Sets a static IP
* Runs user client docker container
