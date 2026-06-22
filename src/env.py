"""Gazebo reinforcement learning environment for the mobile robot."""

import math
import time
from datetime import datetime

import numpy as np
import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from squaternion import Quaternion
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion
from visualization_msgs.msg import MarkerArray

from config import GazeboConfig, LidarConfig, RosTopics
from lidar_processor import LidarProcessor
from visualization import MarkerPublisher
from typing import Optional


class GazeboEnv:
    """ROS/Gazebo environment used by TD3 training.

    The environment exposes the usual RL methods:
        reset() -> state
        step(action) -> next_state, reward, done, target
    """

    def __init__(
        self,
        environment_dim: int,
        lidar_config: Optional[LidarConfig] = None,
        gazebo_config: Optional[GazeboConfig] = None,
        topics: Optional[RosTopics] = None,
    ):
        
        self.environment_dim = environment_dim
        self.lidar_config = lidar_config or LidarConfig()
        self.gazebo_config = gazebo_config or GazeboConfig()
        self.topics = topics or RosTopics()

        self._init_state_variables()
        self._init_robot_pose_messages()

        self.lidar = LidarProcessor(self.environment_dim, self.lidar_config)
        self.velodyne_data = self.lidar.empty_scan()

        self._init_ros_interfaces()
        self.marker_publisher = MarkerPublisher(
            self.goal_marker_pub,
            self.linear_velocity_marker_pub,
            self.angular_velocity_marker_pub,
        )

    def _init_state_variables(self):
        """Initialize variables that describe the current environment state."""
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.yaw = 0.0

        self.goal_x = 0.0
        self.goal_y = 0.0

        self.obs_x = 8.0
        self.obs_y = 0.0

        self.models = ModelStates()
        self.box_state = ModelState()
        self.model_num = 0

        self.upper = 5.0
        self.lower = -5.0
        self.collide = True
        self.initial_dist = 0.0
        self.odom_flag = False
        self.now = datetime.now()

    def _init_robot_pose_messages(self):
        """Create reusable pose messages for resetting the robot."""
        self.set_self_state = ModelState()
        self.set_self_state.model_name = self.gazebo_config.robot_model_name
        self.set_self_state.pose.position.x = 0.0
        self.set_self_state.pose.position.y = 0.0
        self.set_self_state.pose.position.z = 0.0
        self.set_self_state.pose.orientation.x = 0.0
        self.set_self_state.pose.orientation.y = 0.0
        self.set_self_state.pose.orientation.z = 0.0
        self.set_self_state.pose.orientation.w = 0.0

        self.rpose = PoseWithCovarianceStamped()
        self.rpose.header.frame_id = "odom"
        self.rpose.pose.pose.position.x = 0.0
        self.rpose.pose.pose.position.y = 0.0
        self.rpose.pose.pose.position.z = 0.0
        self.rpose.pose.pose.orientation.x = 0.0
        self.rpose.pose.pose.orientation.y = 0.0
        self.rpose.pose.pose.orientation.z = 0.0
        self.rpose.pose.pose.orientation.w = 1.0

    def _init_ros_interfaces(self):
        """Create ROS publishers, subscribers, and service proxies."""
        self.sub_models = rospy.Subscriber(
            self.topics.model_states, ModelStates, self.model_states_callback
        )
        self.vel_pub = rospy.Publisher(self.topics.cmd_vel, Twist, queue_size=1)
        self.set_pose_pub = rospy.Publisher(
            self.topics.set_pose, PoseWithCovarianceStamped, queue_size=1
        )
        self.set_state_pub = rospy.Publisher(
            self.topics.set_model_state, ModelState, queue_size=1
        )

        self.unpause = rospy.ServiceProxy(self.gazebo_config.unpause_service, Empty)
        self.pause = rospy.ServiceProxy(self.gazebo_config.pause_service, Empty)
        self.reset_proxy = rospy.ServiceProxy(self.gazebo_config.reset_world_service, Empty)

        self.goal_marker_pub = rospy.Publisher(
            self.topics.goal_marker, MarkerArray, queue_size=3
        )
        self.linear_velocity_marker_pub = rospy.Publisher(
            self.topics.linear_velocity_marker, MarkerArray, queue_size=1
        )
        self.angular_velocity_marker_pub = rospy.Publisher(
            self.topics.angular_velocity_marker, MarkerArray, queue_size=1
        )

        self.point_cloud_sub = rospy.Subscriber(
            self.topics.point_cloud,
            PointCloud2,
            self.pointcloud_callback,
            queue_size=1,
        )
        self.odom_sub = rospy.Subscriber(
            self.topics.odometry, Odometry, self.odom_callback, queue_size=1
        )

    def pointcloud_callback(self, msg: PointCloud2):
        """Convert the incoming point cloud into the RL laser state."""
        self.velodyne_data = self.lidar.pointcloud_to_bins(msg)

    def model_states_callback(self, models_msg: ModelStates):
        """Store the latest Gazebo model states."""
        self.models = models_msg

    def odom_callback(self, msg: Odometry):
        """Store the robot odometry and yaw angle."""
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_flag = True

        rot_q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion(
            [rot_q.x, rot_q.y, rot_q.z, rot_q.w]
        )

    def step(self, action):
        """Apply one action and return the next RL transition."""
        target = False
        self._publish_action(action)
        self.marker_publisher.publish(self.goal_x, self.goal_y, action)

        self._call_service(self.gazebo_config.unpause_service, self.unpause)
        self._wait_for_odom()
        time.sleep(self.gazebo_config.step_duration_s)
        self._call_service(self.gazebo_config.pause_service, self.pause)

        done, collision, min_laser = self.observe_collision(
            self.velodyne_data, self.lidar_config.min_collision_distance_m
        )
        self.collide = collision

        distance = self._distance_to_goal()
        heading = self.robot_heading()

        if distance < self.gazebo_config.goal_reached_distance_m:
            target = True
            done = True

        state = self._build_state(distance, heading, action)
        reward = self.get_reward(
            target=target,
            collision=collision,
            min_laser=min_laser,
            distance_to_goal=distance,
            initial_distance=self.initial_dist,
            heading=heading,
        )
        return state, reward, done, target

    def reset(self):
        """Reset Gazebo, robot pose, obstacle pose, and return initial state."""
        rospy.logdebug("Resetting Husky Environment")
        self._call_service(self.gazebo_config.pause_service, self.pause)
        self._call_service(self.gazebo_config.reset_world_service, self.reset_proxy)

        self._reset_robot_pose()
        self.set_goal_point()
        self.set_obstacle_positions()
        self.marker_publisher.publish(self.goal_x, self.goal_y, [0.0, 0.0])

        self._call_service(self.gazebo_config.unpause_service, self.unpause)
        time.sleep(self.gazebo_config.reset_duration_s)
        self._call_service(self.gazebo_config.pause_service, self.pause)

        self.initial_dist = self._distance_to_goal()
        heading = self.robot_heading()
        return self._build_state(self.initial_dist, heading, [0.0, 0.0])

    def _publish_action(self, action):
        """Publish linear and angular velocity command."""
        vel_cmd = Twist()
        vel_cmd.linear.x = action[0]
        vel_cmd.angular.z = -action[1]
        self.vel_pub.publish(vel_cmd)

    def _wait_for_odom(self):
        """Block until at least one odometry message has been received."""
        while not self.odom_flag and not rospy.is_shutdown():
            time.sleep(0.2)

    def _reset_robot_pose(self):
        """Place the robot at the origin with zero yaw."""
        quaternion = Quaternion.from_euler(0.0, 0.0, 0.0)
        object_state = self.set_self_state
        object_state.pose.position.x = 0.0
        object_state.pose.position.y = 0.0
        object_state.pose.position.z = 0.135
        object_state.pose.orientation.x = quaternion.x
        object_state.pose.orientation.y = quaternion.y
        object_state.pose.orientation.z = quaternion.z
        object_state.pose.orientation.w = quaternion.w

        self.set_state_pub.publish(object_state)
        self.set_pose_pub.publish(self.rpose)

        self.odom_x = object_state.pose.position.x
        self.odom_y = object_state.pose.position.y

    def set_goal_point(self):
        """Set a random goal point inside the 10 x 10 m arena."""
        robot_pos = np.array([self.odom_x, self.odom_y])

        for _ in range(100):
            x = np.random.uniform(self.gazebo_config.x_min, self.gazebo_config.x_max)
            y = np.random.uniform(self.gazebo_config.y_min, self.gazebo_config.y_max)

            goal_pos = np.array([x, y])

            if np.linalg.norm(goal_pos - robot_pos) >= self.gazebo_config.min_clearance_from_robot:
                self.goal_x = float(x)
                self.goal_y = float(y)
                print(f"GOAL: {self.goal_x:.2f}, {self.goal_y:.2f}")
                return

        raise RuntimeError("Could not find a safe goal position.")

    def set_obstacle_positions(self):
        """Move all Gazebo obstacle models to random safe positions at reset."""

        robot_pos = np.array([self.odom_x, self.odom_y])
        goal_pos = np.array([self.goal_x, self.goal_y])

        placed_positions = []

        for obstacle_name in self.gazebo_config.obstacle_model_names:
            obstacle_pos = self.sample_safe_obstacle_position(
                robot_pos=robot_pos,
                goal_pos=goal_pos,
                placed_positions=placed_positions,
            )
            
            self.move_obstacle_model(obstacle_name, obstacle_pos)

            placed_positions.append(obstacle_pos)

    def sample_safe_obstacle_position(
        self,
        robot_pos,
        goal_pos,
        placed_positions,
        max_attempts=100,
    ):
        """
        Randomly sample an obstacle position that is:
        - away from the robot
        - away from the goal
        - away from other obstacles
        """

        for _ in range(max_attempts):

            x = np.random.uniform(
                self.gazebo_config.x_min,
                self.gazebo_config.x_max,
            )

            y = np.random.uniform(
                self.gazebo_config.y_min,
                self.gazebo_config.y_max,
            )

            candidate = np.array([x, y])

            far_from_robot = (
                np.linalg.norm(candidate - robot_pos)
                >= self.gazebo_config.min_clearance_from_robot
            )

            far_from_goal = (
                np.linalg.norm(candidate - goal_pos)
                >= self.gazebo_config.min_clearance_from_goal
            )

            far_from_others = all(
                np.linalg.norm(candidate - other)
                >= self.gazebo_config.min_clearance_between_obstacles
                for other in placed_positions
            )

            if (
                far_from_robot
                and far_from_goal
                and far_from_others
            ):
                return candidate

        raise RuntimeError(
            "Could not find a valid obstacle position after {} attempts".format(
                max_attempts
            )
        )

    def move_obstacle_model(self, obstacle_name, obstacle_pos):
        """Publish a Gazebo ModelState message to move one obstacle."""
        obstacle_state = ModelState()
        obstacle_state.model_name = obstacle_name

        obstacle_state.pose.position.x = float(obstacle_pos[0])
        obstacle_state.pose.position.y = float(obstacle_pos[1])
        obstacle_state.pose.position.z = 0.0

        obstacle_state.pose.orientation.x = 0.0
        obstacle_state.pose.orientation.y = 0.0
        obstacle_state.pose.orientation.z = 0.0
        obstacle_state.pose.orientation.w = 1.0

        self.set_state_pub.publish(obstacle_state)

    def robot_heading(self) -> float:
        """Return absolute heading error between robot yaw and goal direction."""
        angle_to_goal = math.atan2(
            self.goal_y - self.odom_y, self.goal_x - self.odom_x
        )
        heading = angle_to_goal - self.yaw

        # Normalize to [-pi, pi], then use absolute error.
        heading = math.atan2(math.sin(heading), math.cos(heading))
        return abs(heading)

    def _distance_to_goal(self) -> float:
        """Return Euclidean distance from robot to goal."""
        return np.linalg.norm([self.odom_x - self.goal_x, self.odom_y - self.goal_y])

    def _build_state(self, distance: float, heading: float, action) -> np.ndarray:
        """Combine laser bins and robot variables into one RL state vector."""
        laser_state = [list(self.velodyne_data)]
        robot_state = [distance, heading, action[0], action[1]]
        return np.append(laser_state, robot_state)

    @staticmethod
    def observe_collision(laser_data, collision_distance: float):
        """Detect collision using the minimum laser/bin distance."""
        min_laser = min(laser_data)
        if min_laser < collision_distance:
            return True, True, min_laser
        return False, False, min_laser

    @staticmethod
    def _call_service(service_name: str, service_proxy):
        """Call a Gazebo service with consistent error handling."""
        rospy.wait_for_service(service_name)
        try:
            service_proxy()
        except rospy.ServiceException:
            print(f"{service_name} service call failed")

    @staticmethod
    def get_reward(
        target: bool,
        collision: bool,
        min_laser: float,
        distance_to_goal: float,
        initial_distance: float,
        heading: float,
    ) -> float:
        """Reward function."""

        # Thresholds 
        obstacle_threshold = 0.9    #0.3 in paper
        goal_threshold = 0.2

        # Collision penalty
        if min_laser <= obstacle_threshold:
            r_c = -(100.0 - (min_laser / obstacle_threshold))
        else:
            r_c = 0.0

        # Goal reward
        if distance_to_goal <= goal_threshold:
            r_g = 100.0
        else:
            r_g = 0.0

        # Distance penalty
        if initial_distance > 0.0:
            r_d = -(distance_to_goal / initial_distance)
        else:
            r_d = 0.0

        # Heading penalty
        if abs(heading) > 0.1:
            r_h = -(abs(heading) / math.pi)
        else:
            r_h = 0.0

        return r_c + r_g + r_d + r_h