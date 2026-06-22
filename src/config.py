"""Configuration values for the mobile robot TD3 training project.

Edit this file when you want to change training hyperparameters, robot state
size, LiDAR geometry, ROS topic names, or Gazebo model names.
"""

from dataclasses import dataclass


@dataclass
class LidarConfig:
    """LiDAR processing configuration.

    h_mm and L_mm are used to calculate the processing FOV:
        theta = 2 * atan(h / (2L))

    The point cloud is then reduced into `environment_dim` angular bins.
    """

    h_mm: float = 103.0
    L_mm: float = 100.0
    max_range_m: float = 10.0
    min_collision_distance_m: float = 0.95  # Set to 0.95 for Husky A200 robot
    min_z_m: float = -0.2


@dataclass
class RosTopics:
    """ROS topic names used by the environment."""

    model_states: str = "gazebo/model_states"
    cmd_vel: str = "/cmd_vel"
    set_pose: str = "/set_pose"
    set_model_state: str = "gazebo/set_model_state"
    point_cloud: str = "/points"
    odometry: str = "/odometry/filtered"
    goal_marker: str = "goal_point"
    linear_velocity_marker: str = "linear_velocity"
    angular_velocity_marker: str = "angular_velocity"


@dataclass
class GazeboConfig:
    """Gazebo and environment configuration."""

    robot_model_name: str = "husky"

    obstacle_model_names = [
        "unit_box",
        "unit_box_0",
        "unit_box_1",
        "unit_box_2",
    ]

    pause_service: str = "/gazebo/pause_physics"
    unpause_service: str = "/gazebo/unpause_physics"
    reset_world_service: str = "/gazebo/reset_world"

    step_duration_s: float = 0.2
    reset_duration_s: float = 0.2
    goal_reached_distance_m: float = 0.2

    # Arena limits
    x_min: float = -4.0
    x_max: float = 4.0
    y_min: float = -4.0
    y_max: float = 4.0

    min_clearance_from_robot: float = 1.0
    min_clearance_from_goal: float = 1.0
    min_clearance_between_obstacles: float = 1.0


@dataclass
class TrainingConfig:
    """TD3 training hyperparameters."""

    seed: int = 0
    environment_dim: int = 20
    robot_dim: int = 4
    action_dim: int = 2
    max_action: float = 1.0

    eval_freq: float = 5e3
    max_ep: int = 500
    eval_ep: int = 10
    max_timesteps: float = 5e6
    max_episodes: int = 1000

    expl_noise: float = 1.0
    expl_decay_steps: int = 500000
    expl_min: float = 0.1

    batch_size: int = 200
    discount: float = 0.99999
    tau: float = 0.005
    policy_noise: float = 0.2
    noise_clip: float = 0.5
    policy_freq: int = 2
    buffer_size: float = 1e6
    learning_rate: float = 0.0005

    file_name: str = "TD3_policy"
    save_model: bool = True
    load_model: bool = False
    random_near_obstacle: bool = True
