#!/usr/bin/env python

#######     IMPORT NEEDED LIBRARIES     ####### 

import math
import random
from math import atan2
from math import pow, sqrt

import numpy as np
import ros_numpy as rnp
import os
from os import path

import subprocess
import time


import rospy
import sensor_msgs.point_cloud2 as pc2
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Twist,Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, LaserScan
from tf.transformations import euler_from_quaternion
from squaternion import Quaternion
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray
#from gazebo_connection import GazeboConnection
#from controllers_connection import ControllersConnection
    

class GazeboEnv:
    """Superclass for all Gazebo environments."""

    def __init__(self, launchfile, environment_dim):
        self.environment_dim = environment_dim
        self.odom_x = 0
        self.odom_y = 0
        self.yaw = 0

        self.goal_x = 0
        self.goal_y = 0

        self.upper = 5.0
        self.lower = -5.0
        self.velodyne_data = np.ones(self.environment_dim) * 10
        self.last_odom = None

        self.collide = True
        self.initial_dist = 0


        port = "11311"
        subprocess.Popen(["roscore", "-p", port])

        print("Roscore launched!")

        # Launch the simulation with the given launchfile name
        rospy.init_node("gym", anonymous=True)
        if launchfile.startswith("/"):
            fullpath = launchfile
        else:
            fullpath = os.path.join(os.path.dirname(__file__), "../tools", launchfile)
        if not path.exists(fullpath):
            raise IOError("File " + fullpath + " does not exist")

        subprocess.Popen(["roslaunch", "-p", port, fullpath])
        print("Gazebo launched!")

        # Internal Vars
        # Doesnt have any accesibles
        controllers_list = []
        # It doesnt use namespace
        #robot_name_space = ""
        #reset_controls = False
        #start_init_physics_parameters = False
        #reset_world_or_sim = 'WORLD' #SIMULATION
        #self.gazebo = GazeboConnection(start_init_physics_parameters,reset_world_or_sim)
        #self.controllers_object = ControllersConnection(namespace=robot_name_space, controllers_list=controllers_list)
        #self.reset_controls = reset_controls

        self.set_self_state = ModelState()
        self.set_self_state.model_name = "husky"
        self.set_self_state.pose.position.x = 0.0
        self.set_self_state.pose.position.y = 0.0
        self.set_self_state.pose.position.z = 0.0
        self.set_self_state.pose.orientation.x = 0.0
        self.set_self_state.pose.orientation.y = 0.0
        self.set_self_state.pose.orientation.z = 0.0
        self.set_self_state.pose.orientation.w = 0.0

        self.gaps = [[-np.pi / 2 - 0.03, -np.pi / 2 + np.pi / self.environment_dim]]
        for m in range(self.environment_dim - 1):
            self.gaps.append(
                [self.gaps[m][1], self.gaps[m][1] + np.pi / self.environment_dim]
            )
        self.gaps[-1][-1] += 0.03

        

        # Set up the ROS publishers and subscribers
        self.vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.set_state = rospy.Publisher(
            "gazebo/set_model_state", ModelState, queue_size=10
        )
        self.unpause = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)
        self.pause = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
        self.reset_proxy = rospy.ServiceProxy("/gazebo/reset_world", Empty)
        self.publisher = rospy.Publisher("goal_point", MarkerArray, queue_size=3)
        self.publisher2 = rospy.Publisher("linear_velocity", MarkerArray, queue_size=1)
        self.publisher3 = rospy.Publisher("angular_velocity", MarkerArray, queue_size=1)
        self.velodyne = rospy.Subscriber(
            "/points", PointCloud2, self.velodyne_callback, queue_size=1
        ) #velodyne_points
        self.odom = rospy.Subscriber(
            "/odometry/filtered", Odometry, self.odom_callback, queue_size=1
        )

    # Read velodyne pointcloud and turn it into distance data, then select the minimum value for each angle
    # range as state representation
    def velodyne_callback(self, msg):
        data = rnp.point_cloud2.pointcloud2_to_xyz_array(msg)
        self.velodyne_data = np.ones(self.environment_dim) * 10
        for i in range(len(data)):
            if data[i][2] > -0.2:
                dot = data[i][0] * 1 + data[i][1] * 0
                mag1 = math.sqrt(math.pow(data[i][0], 2) + math.pow(data[i][1], 2))
                mag2 = math.sqrt(math.pow(1, 2) + math.pow(0, 2))
                beta = math.acos(dot / (mag1 * mag2)) * np.sign(data[i][1])
                dist = math.sqrt(data[i][0] ** 2 + data[i][1] ** 2 + data[i][2] ** 2)

                for j in range(len(self.gaps)):
                    if self.gaps[j][0] <= beta < self.gaps[j][1]:
                        self.velodyne_data[j] = min(self.velodyne_data[j], dist)
                        break
        #print('LIDAR DATA: ', self.velodyne_data)

    def odom_callback(self, msg):
        #self.last_odom = odom
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

        rot_q = msg.pose.pose.orientation
        (roll,pitch, self.yaw) = euler_from_quaternion([rot_q.x,rot_q.y,rot_q.z, rot_q.w])

    # Perform an action and read a new state
    def step(self, action):
        target = False

        rospy.logdebug("START STEP")

        # Publish the robot action
        vel_cmd = Twist()
        vel_cmd.linear.x = action[0]
        vel_cmd.angular.z = action[1]
        self.vel_pub.publish(vel_cmd)
        self.publish_markers(action)

        rospy.wait_for_service("/gazebo/unpause_physics")
        try:
            self.unpause()
        except (rospy.ServiceException) as e:
            print("/gazebo/unpause_physics service call failed")

        # propagate state for 0.1 seconds
        time.sleep(0.1)

        rospy.wait_for_service("/gazebo/pause_physics")
        try:
            pass
            self.pause()
        except (rospy.ServiceException) as e:
            print("/gazebo/pause_physics service call failed")

        # read velodyne laser state and check for collision
        done, collision, min_laser = self.observe_collision(self.velodyne_data)
        #print('IS COLLISION? ', collision)
        #print('IS DONE? ', done)
        #print('DISTANCE: ', min_laser)
        self.collide = collision
        v_state = []
        v_state[:] = self.velodyne_data[:]
        laser_state = [v_state]

        # Get distance and orientation to the goal from the robot
        distance = np.linalg.norm(
            [self.odom_x - self.goal_x, self.odom_y - self.goal_y]
        )
        print('ROBOT PRESENT POSITION: ', self.odom_x, self.odom_y)
        heading = self.robots_heading()        

        # Detect if the goal has been reached and give a large positive reward
        if distance < 0.3:
            target = True
            done = True

        robot_state = [distance, heading, action[0], action[1]]
        state = np.append(laser_state, robot_state)
        reward = self.get_rewards(target, collision, distance, self.initial_dist, min_laser, heading) 
        #print('NEXT STATE: ', state)
        return state, reward, done, target

    def reset(self):
        rospy.logdebug("Resetting Husky Environment")
        rospy.wait_for_service("/gazebo/reset_world")
        try:
            self.reset_proxy()

        except rospy.ServiceException as e:
            print("/gazebo/reset_simulation service call failed")

        angle = 0 #np.random.uniform(-np.pi, np.pi)
        quaternion = Quaternion.from_euler(0.0, 0.0, angle)
        object_state = self.set_self_state
        if self.collide:
            x = 0.0
            y = 0.0
        else:
            x = self.odom_x
            y = self.odom_y
          
        object_state.pose.position.x = x
        object_state.pose.position.y = y
        object_state.pose.position.z = 0.0
        object_state.pose.orientation.x = quaternion.x
        object_state.pose.orientation.y = quaternion.y
        object_state.pose.orientation.z = quaternion.z
        object_state.pose.orientation.w = quaternion.w
        self.set_state.publish(object_state)

        self.odom_x = object_state.pose.position.x
        self.odom_y = object_state.pose.position.y
        print('ROBOT INITIAL POISITION: ', self.odom_x," , ",self.odom_y)  

        # set a random goal in empty space in environment
        self.goal_point()

        self.publish_markers([0.0, 0.0])

        # randomly scatter boxes in the environment
        self.obstacle_position()
        

        rospy.wait_for_service("/gazebo/unpause_physics")
        try:
            self.unpause()
        except (rospy.ServiceException) as e:
            print("/gazebo/unpause_physics service call failed")

        time.sleep(0.1)

        rospy.wait_for_service("/gazebo/pause_physics")
        try:
            self.pause()
        except (rospy.ServiceException) as e:
            print("/gazebo/pause_physics service call failed")
        
        v_state = []
        v_state[:] = self.velodyne_data[:]
        laser_state = [v_state]
        
        self.initial_dist = np.linalg.norm(
            [self.odom_x - self.goal_x, self.odom_y - self.goal_y]
        )

        heading = self.robots_heading()        
        robot_state = [self.initial_dist, heading, 0.0, 0.0]
        state = np.append(laser_state, robot_state)
        #print('STATE: ', state)
        return state
    
    def robots_heading(self):
        angle_to_goal = math.atan2(self.goal_y - self.odom_y, self.goal_x - self.odom_x)

        heading = abs(angle_to_goal - self.yaw)
        #if heading > np.pi:
         #   heading -= 2 * np.pi
        #if heading < -np.pi:
         #   heading += 2 * np.pi

        return heading

    def _reset_sim(self):
        """Resets a simulation
        """
        rospy.logdebug("RESET SIM START")
        if self.reset_controls :
            rospy.logdebug("RESET CONTROLLERS")
            self.gazebo.unpauseSim()
            self.controllers_object.reset_controllers()
            self._check_all_systems_ready()
            self._set_init_pose()
            self.gazebo.pauseSim()
            self.gazebo.resetSim()
            self.gazebo.unpauseSim()
            self.controllers_object.reset_controllers()
            self._check_all_systems_ready()
            self.gazebo.pauseSim()

        else:
            rospy.logdebug("DONT RESET CONTROLLERS")
            self.gazebo.unpauseSim()
            #self._check_all_systems_ready()
            #self._set_init_pose()
            self.gazebo.pauseSim()
            self.gazebo.resetSim()
            self.gazebo.unpauseSim()
            #self._check_all_systems_ready()
            self.gazebo.pauseSim()

        rospy.logdebug("RESET SIM END")
        return True

    def _set_init_pose(self):
        """Sets the Robot in its init pose
        """
        raise NotImplementedError()

    def _check_all_systems_ready(self):
        """
        Checks that all the sensors, publishers and other simulation systems are
        operational.
        """
        raise NotImplementedError()
    
    # Checking for proper goal position 
    def goal_point(self):
        goal_ok = True

        obstacle = [[-3,3],[3,-3],[3,3],[-3,-3],[1,2],[-1,-2],[-1,2],[1,-2],[4,4],[-4,-4],
                    [-4,4],[4,-4],[2,0],[0,2],[-2,0],[0,-2]]

        while True:
            distance = []
            x = np.random.randint(-5,5)
            y = np.random.randint(-5,5)
            for _ in range(len(obstacle)):
                distance.append(sqrt(pow(obstacle[_][0]-x,2)+pow(obstacle[_][1]-y,2)))
            if min(distance) > 1 and (not(x==0 and y == 0)):
                break
        
        self.goal_x = x 
        self.goal_y = y
        print("GOAL: ", self.goal_x, self.goal_y)
         
    def obstacle_position(self):

        obstacle = [[-3,3],[3,-3],[3,3],[-3,-3],[1,2],[-1,-2],[-1,2],[1,-2],[4,4],[-4,-4],
                    [-4,4],[4,-4],[2,0],[0,2],[-2,0],[0,-2]]
        
        for i in range(4):
            name = "unit_box_" + str(i)

            x = 0
            y = 0
            #obs_ok = False
            #while not obs_ok:
            rand_pos = np.random.randint(16, size=1)
            for j in rand_pos:
                rands = obstacle[j]
            x = rands[0]
            y = rands[1]
            #distance_to_robot = np.linalg.norm([x - self.odom_x, y - self.odom_y])
            #distance_to_goal = np.linalg.norm([x - self.goal_x, y - self.goal_y])

            #if distance_to_robot < 1 or distance_to_goal < 1:
                #obs_ok = False
            print("OBSTACLE ", str(i), "POSITION ", x,y)
            box_state = ModelState()
            box_state.model_name = name
            box_state.pose.position.x = x
            box_state.pose.position.y = y
            box_state.pose.position.z = 0.0
            box_state.pose.orientation.x = 0.0
            box_state.pose.orientation.y = 0.0
            box_state.pose.orientation.z = 0.0
            box_state.pose.orientation.w = 1.0
            self.set_state.publish(box_state)
       
    def publish_markers(self, action):
        # Publish visual data in Rviz
        markerArray = MarkerArray()
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.type = marker.CUBE
        marker.action = marker.ADD
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.01
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.pose.orientation.w = 1.0
        marker.pose.position.x = self.goal_x
        marker.pose.position.y = self.goal_y
        marker.pose.position.z = 0

        markerArray.markers.append(marker)

        self.publisher.publish(markerArray)

        markerArray2 = MarkerArray()
        marker2 = Marker()
        marker2.header.frame_id = "odom"
        marker2.type = marker.CUBE
        marker2.action = marker.ADD
        marker2.scale.x = abs(action[0])
        marker2.scale.y = 0.1
        marker2.scale.z = 0.01
        marker2.color.a = 1.0
        marker2.color.r = 0.0
        marker2.color.g = 1.0
        marker2.color.b = 0.0
        marker2.pose.orientation.w = 1.0
        marker2.pose.position.x = 5
        marker2.pose.position.y = 0
        marker2.pose.position.z = 0

        markerArray2.markers.append(marker2)
        self.publisher2.publish(markerArray2)

        markerArray3 = MarkerArray()
        marker3 = Marker()
        marker3.header.frame_id = "odom"
        marker3.type = marker.CUBE
        marker3.action = marker.ADD
        marker3.scale.x = abs(action[1])
        marker3.scale.y = 0.1
        marker3.scale.z = 0.01
        marker3.color.a = 1.0
        marker3.color.r = 0.0
        marker3.color.g = 1.0
        marker3.color.b = 0.0
        marker3.pose.orientation.w = 1.0
        marker3.pose.position.x = 5
        marker3.pose.position.y = 0.2
        marker3.pose.position.z = 0

        markerArray3.markers.append(marker3)
        self.publisher3.publish(markerArray3)

    @staticmethod
    def observe_collision(laser_data):
        # Detect a collision from laser data
        min_laser = min(laser_data)
        if min_laser < 1:
            return True, True, min_laser
        return False, False, min_laser

    @staticmethod
    def get_rewards(target, collision, distance,initial_dist,min_laser,heading):
        rc = 0.0
        rg = 0.0
        rh = 0.0
        rd = 0.0
        if target:
            rg =  10.0
        if collision:
                rc =  -(10 - min_laser/0.35)   
        rd = - (distance/initial_dist)
        if heading > 0.1:
            rh = -1 * (heading/np.pi)
        reward = rg + rc + rd+ rh
        print("rg: " + str(rg) + "rc: " + str(rc)+"rd: " + str(rd)+ "rh: " + str(rh)+ "reward: " + str(reward))
        return reward