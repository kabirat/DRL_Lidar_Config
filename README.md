# The Impact of LiDAR Configuration on Goal-Based Navigation within a Deep Reinforcement Learning Framework

# [Paper]
This repository is implemented on a [paper](https://www.mdpi.com/1424-8220/23/24/9732) with a [video](https://youtu.be/EghnBnaeDeM?si=Sn1SDGhiNv6CEJMi) demonstration. If you find this repository useful, please cite it using:
```
@article{olayemi2023impact,
  title={The impact of LiDAR configuration on goal-based navigation within a deep reinforcement learning framework},
  author={Olayemi, Kabirat and Van, Mien and McLoone, Se{\'a}n and McIlvanna, Stephen and Sun, Yuzhu and Close, Jack and Nhat, Nguyen Minh},
  journal={Sensors (Basel, Switzerland)},
  year={2023},
  publisher={MDPI AG}
}
```
# [Abstract]
Over the years, deep reinforcement learning (DRL) has shown great potential in mapless autonomous robot navigation and path planning. These DRL methods rely on robots equipped with different light detection and range (LiDAR) sensors with a wide field of view (FOV) configuration to perceive their environment. These types of LiDAR sensors are expensive and are not suitable for small-scale applications. In this paper, we address the performance effect of the LiDAR sensor configuration in DRL models. Our focus is on avoiding static obstacles ahead. We propose a novel approach that determines an initial FOV by calculating an angle of view using the sensor’s width and the minimum safe distance required between the robot and the obstacle. The beams returned within the FOV, the robot’s velocities, the robot’s orientation to the goal point, and the distance to the goal point are used as the input state to generate new velocity values as the output action of the DRL. The cost function of collision avoidance and path planning is defined as the reward of the DRL model. To verify the performance of the proposed method, we adjusted the proposed FOV by ±10◦ giving a narrower and wider FOV. These new FOVs are trained to obtain collision avoidance and path planning DRL models to validate the proposed method. Our experimental setup shows that the LiDAR configuration with the computed angle of view as its FOV performs best with a success rate of 98% and a lower time complexity of 0.25 m/s. Additionally, using a Husky Robot, we demonstrate the model’s good performance and applicability in the real world.

# [How to Install]
## Required Softwares
- Install Ubuntu 20.04
- Install Ros Noetic following the installation [here](https://wiki.ros.org/Installation/Ubuntu).
- Install Husky ROS files. Usually, the first set of commands you find on the page is required. The installation installation can be found [here](https://www.clearpathrobotics.com/assets/guides/noetic/ros/Drive%20a%20Husky.html).
- Install [Tensorflow](https://www.tensorflow.org/install/pip).
- Install [Pytorch](https://www.linode.com/docs/guides/pytorch-installation-ubuntu-2004/).

## Clone the Repository
```
- If you already have catkin_ws/src folder then chage directory using:
  - cd catkin_ws/src
- Else
  - Create a catkin_ws folder using: mkdir catkin_ws
  - Change directory to catkin_ws: cd catkin_ws
  - Create another folder src in catkin_ws: mkdir src
  - Change directory to src: cd src
- git clone https://github.com/kabirat/lidar_drl/
```
# [Training Process]
- Open a new terminal
```
- export ROS_HOSTNAME=localhost
- export ROS_MASTER_URI=http://localhost:11311
- export ROS_PORT_SIM=11311
- export GAZEBO_RESOURCE_PATH=catkin_ws/src/lidar_drl/tools
- source ~/catkin_ws/src/devel/setup.bash
- cd catkin_ws/src/lidar_drl/src
- python3 training.py
```
## Training result
- Open a new terminal
```
- cd catkin_ws/src/lidar_drl/src
- tensorboard --logdir runs
- Copy the URL link and paste in a browser e.g Firefox or Chrome
```
**The training process can be halted at any point by simply keying ctrl+C**.

# [Testing Process]
- Open a new terminal
```
- export ROS_HOSTNAME=localhost
- export ROS_MASTER_URI=http://localhost:11311
- export ROS_PORT_SIM=11311
- export GAZEBO_RESOURCE_PATH=catkin_ws/src/lidar_drl/tools
- source ~/catkin_ws/src/devel/setup.bash
- cd catkin_ws/src/lidar_drl/src
- python3 testing.py
```
## Project Structure

    ├── LICENSE
    ├── README.md                 <- The top-level README for developers/collaborators using this project.
    ├── catkin_ws                 <- Original Source Code of the challenge hosted by omdena. Can be used as a reference code for the current project goal.
    │   └── src                   <- Folder containing the Husky definion e.g husky gazebo, urdf, viz, lidar scan, etc
    │
    ├── tools                     <- Folder containing the launch and world definition files
    │ 
    │   
    ├── src                       <- Source code folder for this project
        │
        ├── training.py           <- The training file
        │   
        ├── testing.py            <- The testing file
        │
        ├── env.py                <- The environment definition file
        │
        ├── relay_buffer.py       <- The replay buffer for the neural network
        │
        ├── runs                  <- Folder to store the run files
        │
        ├──  runtime_models       <- Folder to save the actor and critic models during runtime after every ten epoch
        │
        ├── models                <- Folder to save the final actor and critic models
        │
        └── results               <- Folder to store NumPy array file created by the Python software package.
--------
