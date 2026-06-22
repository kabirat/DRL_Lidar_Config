# The Impact of LiDAR Configuration on Goal-Based Navigation within a Deep Reinforcement Learning Framework

This repository contains the implementation of the methodology presented in the paper:

**The Impact of LiDAR Configuration on Goal-Based Navigation within a Deep Reinforcement Learning Framework**

Published in *Sensors (MDPI)*.

---

## Related Resources

📄 **Paper:** https://www.mdpi.com/1424-8220/23/24/9732

🎥 **Video Demonstration:** https://youtu.be/EghnBnaeDeM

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

## Overview

Deep Reinforcement Learning (DRL) has demonstrated significant potential for mapless autonomous robot navigation and path planning. Most existing DRL navigation approaches rely on LiDAR sensors with wide Field-of-View (FOV) configurations, which can be costly and unsuitable for small-scale robotic platforms.

This project investigates the effect of LiDAR sensor configuration on DRL-based navigation performance. The proposed method computes an optimal LiDAR FOV based on sensor geometry and the minimum safe obstacle distance required by the robot.

The resulting state representation consists of:

* LiDAR measurements within the selected FOV
* Linear velocity
* Angular velocity
* Distance to the goal
* Orientation to the goal

A TD3-based Actor-Critic architecture learns collision avoidance and goal-directed navigation policies through reward-driven interactions with the environment.

Experimental results demonstrate that the proposed FOV configuration achieves:

* **98% navigation success rate**
* Improved obstacle avoidance performance
* Reduced computational complexity
* Average navigation speed of **0.25 m/s**

The approach was validated both in simulation and on a real Husky A200 mobile robot.

---

# Method Overview

<p align="center">
  <img src="docs/framework_architecture.png" alt="DRL Navigation Framework" width="900">
</p>

The navigation framework integrates perception, localization, and decision-making components within a Deep Reinforcement Learning pipeline.

## Perception

The robot observes its environment using:

* **LiDAR Pointcloud** (`/point`)
* **IMU/Odometry Data** (`/odometry/filtered`)

These measurements provide information about surrounding obstacles and robot motion.

## Localization

Sensor information is processed to estimate:

* Robot pose
* Robot orientation
* Goal position relative to the robot

## State Representation

The DRL agent receives:

* LiDAR beams within the selected FOV
* Distance to the goal
* Heading angle to the goal
* Linear velocity
* Angular velocity

## Decision Making

A Twin Delayed Deep Deterministic Policy Gradient (TD3) architecture is employed.

### Actor Network

Generates navigation commands:

* Linear velocity
* Angular velocity

### Critic Network

Evaluates action quality and guides policy improvement.

### Reward Function

Encourages:

* Goal reaching
* Efficient navigation
* Safe obstacle avoidance

while penalizing:

* Collisions
* Unsafe trajectories
* Inefficient movements

## Robot Control

The trained policy outputs velocity commands that are executed by the Husky robot to perform autonomous navigation.

---

# System Requirements

## Software Dependencies

The project was developed and tested using:

* Ubuntu 20.04
* ROS Noetic
* Gazebo Simulator
* Python 3.8+
* TensorFlow
* PyTorch

### ROS Noetic

Install ROS Noetic following the official guide:

https://wiki.ros.org/Installation/Ubuntu

### Husky ROS Packages

Install Husky packages according to:

https://www.clearpathrobotics.com/assets/guides/noetic/ros/Drive%20a%20Husky.html

### TensorFlow

https://www.tensorflow.org/install/pip

### PyTorch

https://pytorch.org/get-started/locally/

---

# Repository Setup

## Clone the Repository

If a Catkin workspace already exists:

```bash
cd ~/catkin_ws/src

git clone https://github.com/kabirat/DRL_lidar_Config.git
```

Otherwise:

```bash
mkdir -p ~/catkin_ws/src

cd ~/catkin_ws/src

git clone https://github.com/kabirat/DRL_lidar_Config.git
```

## Build Workspace

```bash
cd ~/catkin_ws

catkin_make

source devel/setup.bash
```

---

# Training

## Launch Gazebo

Open a terminal and start the Husky simulation:

```bash
roslaunch husky_gazebo empty_world.launch
```

## Train the Agent

Open a second terminal:

```bash
source ~/catkin_ws/devel/setup.bash

cd ~/catkin_ws/src/DRL_lidar_Config/src

python3 train.py
```

---

# Monitoring Training

TensorBoard can be used to visualize training metrics.

```bash
cd ~/catkin_ws/src/DRL_lidar_Config/src

tensorboard --logdir runs
```

Open the generated URL in your preferred web browser.

> Training can be terminated safely at any time using `Ctrl + C`.

---

# Evaluation

After training, evaluate the learned policy using:

```bash
python3 evaluation.py
```

Performance metrics and navigation statistics will be stored in the `results/` directory.

---

# Project Structure

```text
DRL_lidar_Config/
│
├── LICENSE
├── README.md
│
├── docs/
│   └── framework_architecture.png
│
└── src/
    ├── config.py
    ├── env.py
    ├── evaluation.py
    ├── lidar_processor.py
    ├── networks.py
    ├── replay_buffer.py
    ├── td3_agent.py
    ├── train.py
    ├── visualization.py
    │
    ├── results/
    │   └── Generated NumPy result files
    │
    ├── runs/
    │   └── TensorBoard logs
    │
    ├── models/
    │   └── Final trained models
    │
    └── runtime_models/
        └── Intermediate checkpoints
```

---

# Results

The proposed LiDAR FOV configuration was compared against wider and narrower alternatives generated by adjusting the computed FOV by ±10°.

| Configuration      | Success Rate |
| ------------------ | ------------ |
| Proposed FOV       | 98%          |
| Proposed FOV - 10° | Lower        |
| Proposed FOV + 10° | Lower        |

The computed FOV consistently achieved superior navigation performance while reducing sensing requirements.

---

# Features

* TD3-based Deep Reinforcement Learning
* Goal-directed autonomous navigation
* LiDAR FOV optimization
* Static obstacle avoidance
* Gazebo simulation environment
* Husky A200 deployment
* TensorBoard visualization
* Model checkpointing
* ROS Noetic compatible

---

# Future Work

Potential extensions include:

* Dynamic obstacle avoidance
* Multi-robot navigation
* Sim-to-real domain adaptation
* Sensor fusion with RGB-D cameras
* Outdoor large-scale deployments

---

# License

This project is released under the terms specified in the LICENSE file.

---

## Acknowledgements

This work was developed as part of research into autonomous robot navigation using Deep Reinforcement Learning and optimized LiDAR sensing strategies.
