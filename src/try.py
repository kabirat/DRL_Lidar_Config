#!/usr/bin/env python
import rospy
import os
import time
import numpy as np
from numpy import inf
import torch
import torch.nn as nn
import torch.nn.functional as F
from os import path
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from math import atan2
import math
import random
from math import atan2
from math import pow, sqrt
import numpy as np
import subprocess
import time

from geometry_msgs.msg import Twist,Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, LaserScan

import sys
import ros_numpy as rnp
sys.path.append(os.path.dirname(os.path.abspath(os.path.dirname(__file__))))
from torch.utils.tensorboard import SummaryWriter
import sensor_msgs.point_cloud2 as pc2
writer = SummaryWriter('AC_log')

pub = None
x = 0.0
y = 0.0
theta = 0.0
direction = ''


def newOdom(msg):
    global x,y,theta

    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y

    rot_q = msg.pose.pose.orientation
    (roll,pitch, theta) = euler_from_quaternion([rot_q.x,rot_q.y,rot_q.z, rot_q.w])

def re_route(direction):
    #global distance_to_goal
    
    while direction == 'True':
        sub = rospy.Subscriber('/odometry/filtered', Odometry, newOdom)
        inc_x = goal.x - x
        inc_y = goal.y - y
        angle_to_goal = atan2(inc_y,inc_x)
        distance_to_goal = np.sqrt(inc_x * inc_x + inc_y * inc_y)
        rospy.loginfo('True distance to goal = ' + str(distance_to_goal))
        if distance_to_goal < 0.3:
            msg.linear.x = 0.0
            msg.angular.z = 0.0
        else:
            msg.linear.x = 0.5
            msg.angular.z = 0.0
        pub.publish(msg)
        r.sleep()

    while direction == 'False':
        sub = rospy.Subscriber('/odometry/filtered', Odometry, newOdom)
        inc_x = goal.x - x
        inc_y = goal.y - y
        angle_to_goal = atan2(inc_y,inc_x)
        distance_to_goal = np.sqrt(inc_x * inc_x + inc_y * inc_y)
        rospy.loginfo('False distance to goal = ' + str(distance_to_goal))
        if abs(angle_to_goal - theta) > 0.1:
            msg.linear.x = 0.0
            msg.angular.z = 0.3
        else:
            direction = 'True'
            msg.linear.x = 0.5
            msg.angular.z = 0.0
        pub.publish(msg)
        r.sleep()

def clbk_laser(msg):
    regions = {
        'right': min(min(msg.ranges[0:143]),10),
        'fright': min(min(msg.ranges[144:287]),10),
        'front': min(min(msg.ranges[288:431]),10),
        'fleft': min(min(msg.ranges[432:575]),10),
        'left': min(min(msg.ranges[576:713]),10),
        }

    take_action(regions)

def take_action(regions):
    msg = Twist()
    linear_x = 0
    angular_z = 0
    dirt = 'True'
    state_description = ''

    if regions['front'] > 1 and regions['fleft'] > 1 and regions['fright'] > 1:
        state_description = 'case 1 - nothing'
        linear_x = 0.6
        angular_z = 0
    elif regions['front'] < 1 and regions['fleft'] > 1 and regions['fright'] > 1:
        state_description = 'case 2 - front'
        dirt = 'False'
        linear_x = 0
        angular_z = -0.3
    elif regions['front'] > 1 and regions['fleft'] > 1 and regions['fright'] < 1:
        state_description = 'case 3 - fright'
        dirt = 'False'        
        linear_x = 0
        angular_z = -0.3
    elif regions['front'] > 1 and regions['fleft'] < 1 and regions['fright'] > 1:
        state_description = 'case 4 - fleft'
        dirt = 'False'
        linear_x = 0
        angular_z = 0.3
    elif regions['front'] < 1 and regions['fleft'] > 1 and regions['fright'] < 1:
        state_description = 'case 5 - front and fright'
        dirt = 'False'
        linear_x = 0
        angular_z = -0.3
    elif regions['front'] < 1 and regions['fleft'] < 1 and regions['fright'] > 1:
        state_description = 'case 6 - front and fleft'
        dirt = 'False'
        linear_x = 0
        angular_z = 0.3
    elif regions['front'] < 1 and regions['fleft'] < 1 and regions['fright'] < 1:
        state_description = 'case 7 - front and fleft and fright'
        dirt = 'False'
        linear_x = 0
        angular_z = -0.3
    elif regions['front'] > 1 and regions['fleft'] < 1 and regions['fright'] < 1:
        dirt = 'False'
        state_description = 'case 8 - fleft and fright'
        linear_x = 0
        angular_z = -0.3
    else:
        state_description = 'unknown case'
        rospy.loginfo(regions)

    rospy.loginfo(state_description)
    rospy.loginfo(dirt)
    msg.linear.x = linear_x
    msg.angular.z = angular_z
    pub.publish(msg)
    
    re_route(dirt)

def velodyne_callback(msg):
        data = rnp.point_cloud2.pointcloud2_to_xyz_array(msg)
        velodyne_data = np.ones(20) * 10
        for i in range(len(data)):
            if data[i][2] > -0.2:
                dot = data[i][0] * 1 + data[i][1] * 0
                mag1 = math.sqrt(math.pow(data[i][0], 2) + math.pow(data[i][1], 2))
                mag2 = math.sqrt(math.pow(1, 2) + math.pow(0, 2))
                beta = math.acos(dot / (mag1 * mag2)) * np.sign(data[i][1])
                dist = math.sqrt(data[i][0] ** 2 + data[i][1] ** 2 + data[i][2] ** 2)

                for j in range(len(gaps)):
                    if gaps[j][0] <= beta < gaps[j][1]:
                        velodyne_data[j] = min(velodyne_data[j], dist)
                        break
        print ("Lidar data: ",velodyne_data)

if __name__ == "__main__":
        port = "11311"
        subprocess.Popen(["roscore", "-p", port])

        print("Roscore launched!")

        # Launch the simulation with the given launchfile name
        rospy.init_node("gym", anonymous=True)
        launchfile = "main_world.launch"
        if launchfile.startswith("/"):
            fullpath = launchfile
        else:
            fullpath = os.path.join(os.path.dirname(__file__), "../tools", launchfile)
        if not path.exists(fullpath):
            raise IOError("File " + fullpath + " does not exist")

        subprocess.Popen(["roslaunch", "-p", port, fullpath])
        print("Gazebo launched!")

        gaps = [[-np.pi / 2 - 0.03, -np.pi / 2 + np.pi / 20]]
        for m in range(20 - 1):
            gaps.append(
                [gaps[m][1], gaps[m][1] + np.pi / 20]
            )
        gaps[-1][-1] += 0.03

        pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        sub = rospy.Subscriber('/odometry/filtered', Odometry, newOdom)
        velodyne = rospy.Subscriber(
            "/points", PointCloud2, velodyne_callback, queue_size=1
        ) 
        msg = Twist()
        r = rospy.Rate(4)
        goal = Point()
        #goal.x = 5
        #goal.y = 5
        path_list = [(0,-5)]
        point_index = 0
        while not rospy.is_shutdown():
                if point_index < len(path_list):
                    goal.x = path_list[point_index][0]
                    goal.y = path_list[point_index][1]
                else:
                    break
                inc_x = goal.x - x
                inc_y = goal.y - y
                angle_to_goal = atan2(inc_y,inc_x)
                distance_to_goal = np.sqrt(inc_x * inc_x + inc_y * inc_y)
                
                if distance_to_goal >= 0.3:
                    heading = abs(angle_to_goal - theta)
                    #print("HEADING: ", heading)
                    if heading > 0.1:
                        msg.linear.x = 0.0
                        msg.angular.z = 0.3
                    else:
                        #direction = 'True'
                        msg.linear.x = 0.5
                        msg.angular.z = 0.0
                    pub.publish(msg)
                else:
                    point_index += 1
                r.sleep()