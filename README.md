# The Impact of LiDAR Configuration on Goal-Based Navigation within a Deep Reinforcement Learning Framework

This repository contains the implementation of the methodology presented in the paper:

**"The Impact of LiDAR Configuration on Goal-Based Navigation within a Deep Reinforcement Learning Framework"**

Published in the journal MDPI Sensors.

## Related Resources

* **Paper:** https://www.mdpi.com/1424-8220/23/24/9732
* **Video Demonstration:** https://youtu.be/EghnBnaeDeM

If you use this repository in your research, please cite:

```bibtex
@article{olayemi2023impact,
  title={The impact of LiDAR configuration on goal-based navigation within a deep reinforcement learning framework},
  author={Olayemi, Kabirat and Van, Mien and McLoone, Seán and McIlvanna, Stephen and Sun, Yuzhu and Close, Jack and Nhat, Nguyen Minh},
  journal={Sensors},
  year={2023},
  publisher={MDPI AG}
}
```

---

# Abstract

Deep Reinforcement Learning (DRL) has demonstrated significant potential for mapless autonomous robot navigation and path planning. Most existing DRL navigation approaches rely on LiDAR sensors with wide Field-of-View (FOV) configurations, which can be costly and unsuitable for small-scale robotic platforms.

This work investigates the influence of LiDAR sensor configuration on DRL-based navigation performance. The proposed approach computes an optimal LiDAR FOV based on the sensor width and the minimum safe distance required between the robot and nearby obstacles. LiDAR beams within the computed FOV, together with robot velocity, orientation to the goal, and distance to the goal, form the state space of the DRL agent. The agent outputs velocity commands while learning collision avoidance and path-planning behaviors through a reward function.

To evaluate the proposed method, the computed FOV was adjusted by ±10° to create narrower and wider configurations. Separate DRL models were trained and tested using these configurations. Experimental results show that the proposed FOV achieves the best performance, obtaining:

* **98% navigation success rate**
* **Improved obstacle avoidance capability**
* **Lower time complexity**
* **Average navigation speed of 0.25 m/s**

The approach was further validated on a Husky mobile robot, demonstrating strong transferability from simulation to real-world deployment.

---

# System Requirements

## Software Dependencies

The project was developed and tested using:

* Ubuntu 20.04
* ROS Noetic
* Gazebo Simulator
* TensorFlow
* PyTorch

### Install ROS Noetic

Follow the official ROS installation guide:

https://wiki.ros.org/Installation/Ubuntu

### Install Husky Packages

Install the Husky ROS packages following:

https://www.clearpathrobotics.com/assets/guides/noetic/ros/Drive%20a%20Husky.html

### Install TensorFlow

https://www.tensorflow.org/install/pip

### Install PyTorch

https://www.linode.com/docs/guides/pytorch-installation-ubuntu-2004/

---

# Repository Setup

## Clone the Repository

If a Catkin workspace already exists:

```bash
cd ~/catkin_ws/src
git clone https://github.com/kabirat/lidar_drl.git
```

Otherwise, create a new workspace:

```bash
mkdir -p ~/catkin_ws/src

cd ~/catkin_ws/src

git clone https://github.com/kabirat/lidar_drl.git
```

Build the workspace:

```bash
cd ~/catkin_ws

catkin_make

source devel/setup.bash
```

---

# Training

Open a new terminal and configure the environment:

```bash
export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
export ROS_PORT_SIM=11311

export GAZEBO_RESOURCE_PATH=~/catkin_ws/src/lidar_drl/tools

source ~/catkin_ws/devel/setup.bash

cd ~/catkin_ws/src/lidar_drl/src

python3 training.py
```

## Monitoring Training Progress

Launch TensorBoard:

```bash
cd ~/catkin_ws/src/lidar_drl/src

tensorboard --logdir runs
```

Open the generated URL in your browser (e.g., Firefox or Chrome).

> Training can be stopped safely at any time using `Ctrl + C`.

---

# Testing

To evaluate a trained model:

```bash
export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
export ROS_PORT_SIM=11311

export GAZEBO_RESOURCE_PATH=~/catkin_ws/src/lidar_drl/tools

source ~/catkin_ws/devel/setup.bash

cd ~/catkin_ws/src/lidar_drl/src

python3 testing.py
```

---

# Project Structure

```text
lidar_drl/
│
├── LICENSE
├── README.md
│
├── catkin_ws/
│   └── src/
│       ├── husky_gazebo/
│       ├── husky_description/
│       ├── husky_control/
│       └── other Husky ROS packages
│
├── tools/
│   ├── launch files
│   └── Gazebo world definitions
│
└── src/
    ├── training.py
    ├── testing.py
    ├── env.py
    ├── replay_buffer.py
    │
    ├── runs/
    │   └── TensorBoard logs
    │
    ├── runtime_models/
    │   └── Checkpoints saved every 10 epochs
    │
    ├── models/
    │   └── Final trained actor and critic models
    │
    └── results/
        └── Generated NumPy result files
```

---

# Features

* Deep Reinforcement Learning-based mapless navigation
* Goal-directed path planning
* LiDAR FOV optimisation
* Static obstacle avoidance
* Simulation training using Gazebo
* Real-world deployment on Husky robot
* TensorBoard training visualisation
* Actor-Critic model checkpointing

---

# License

This project is released under the terms specified in the LICENSE file.
