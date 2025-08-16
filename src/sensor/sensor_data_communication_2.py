#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Created on Thu Aug  6 18:07:41 2020
@author: JHP
"""
import rospy
import numpy as np
import matplotlib.pyplot as plt
import copy
import math
# import mathdir.cubic_spline_planner
# import mathdir.cartesian_frenet_conversion
# import path_planner2
# import MPC_wheel_acceleration_planner
from math import tan, atan2, cos, sin, pi
from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import LaserScan
#from macaron_2.msg import Candidate_path
from std_msgs.msg import Float64, Float64MultiArray
from macaron_2.msg import erp42_read
from macaron_2.msg import Vel_ld
import sensor_data_communication

GPS_LIDAR_OFFSET = 1.3

class sensor_data_communicationer :
    
    def __init__(self) :
        self.laser_sub = rospy.Subscriber('scan', LaserScan, self.get_scan_callback, queue_size = 1)
        self.tm_sub = rospy.Subscriber('current_gps', Pose, self.get_pose_callback, queue_size = 1)
        self.heading_sub = rospy.Subscriber('heading_gps', Float64, self.get_heading_callback, queue_size = 1)
        self.tm_sub2 = rospy.Subscriber('current_viogps', Pose, self.get_pose2_callback, queue_size = 1)
        self.heading_sub2 = rospy.Subscriber('heading_viogps', Float64, self.get_heading2_callback, queue_size = 1)
        self.erp42_write_sub = rospy.Subscriber('erp42_read', erp42_read, self.get_erp42_read_callback, queue_size = 1)
        #self.vel_ld_sub = rospy.Subscriber('vel_ld', Vel_ld, self.vel_ld_callback, queue_size = 1)
        #self.kappa_sub = rospy.Subscriber('kappa',Float64MultiArray,self.get_kappa_callback,queue_size=1)

        self.scan_data = []
        self.current_pose = []
        self.heading = -999
        self.current_pose2 = []
        self.heading2 = -999
        #self.ld = 0
        self.current_car_erp42 = erp42_read()
        #self.kappa = Float64MultiArray()
        self.scan_flag = False
        self.pose_flag = False
        self.head_flag = False
        #self.ld_flag = False
        self.speed_flag = False
        #self.kappa_flag = False

    #def get_kappa_callback(self,kappa):
    #    self.kappa = kappa.data
    #    self.kappa_flag = True
    #    print('kappa_on',kappa)
    def get_scan_callback(self, scan) :
        # Lidar Property
        self.scan_data = scan
        self.scan_flag = True
        #print("scan")
        # Localize obstacle in tm_xy coordinate
    
    def get_pose_callback(self, pose) :
        #print("pose",pose)
        self.current_pose = [pose.position.x, pose.position.y]
        #print("current",self.current_pose)
        self.pose_flag = True
        #print("hi")
        
        
    def get_heading_callback(self, heading) : 
        self.heading = heading.data
        self.head_flag = True
        #print("bye")
    
    def get_pose2_callback(self, pose) :
        #print("pose",pose)
        self.current_pose2 = [pose.position.x, pose.position.y]
        #print("current",self.current_pose)
        #self.pose_flag = True
        #print("hi")
        
    def get_heading2_callback(self, heading) : 
        self.heading2 = heading.data
        #self.head_flag = True
        #print("bye")

    def get_erp42_read_callback(self, erp42_read):
        self.current_car_erp42 = erp42_read
        self.speed_flag = True
        #print("car")#

    #def vel_ld_callback(self,vel_ld):
    #    self.ld = vel_ld.ld
    #    self.ld_flag = True
    def get_current_obstacles(self) :
        resolution = 3
        T = [[cos(self.heading), -sin(self.heading), self.current_pose[0]], \
             [ sin(self.heading),cos(self.heading), self.current_pose[1]], \
             [      0      ,       0      ,         1      ]]       # transform matrix, which is tranform lidar_xy coordinate to tm coordinate.
        
        last_scan_data = self.scan_data
        scan_data_for_search = []
        obs_xy = np.empty((1, 3))
        for i in range(0, 540):
            scan_data_for_search.append(last_scan_data.ranges[i+135])
            if np.isinf(scan_data_for_search[i]) or scan_data_for_search[i] < 0.1 or scan_data_for_search[i] > 20: # -90~90
                scan_data_for_search[i] = 25
            if scan_data_for_search[i] <= 15:
                obs_x = scan_data_for_search[i]*sin(np.deg2rad(float(i)/resolution)) + GPS_LIDAR_OFFSET
                obs_y = -scan_data_for_search[i]*cos(np.deg2rad(float(i)/resolution))
                obs_xy = np.append(obs_xy, [np.dot(T, np.transpose([obs_x, obs_y, 1]))], axis=0)
        obs_xy = np.delete(obs_xy, (0), axis=0) #axis 0  = row delete
        obs_xy = np.delete(obs_xy, (2), axis=1) #axis=1 = column delte
        return obs_xy
    
    def get_current_tm_and_heading(self) :
        return self.current_pose[0], self.current_pose[1], self.heading

    def get_current_tm_and_heading2(self) :
        return self.current_pose2[0], self.current_pose2[1], self.heading2
    
    def get_current_car_state(self):
        return self.current_pose[0], self.current_pose[1], self.heading, self.current_car_erp42.read_speed / 36.0
    def get_current_ld(self):
        return self.ld
    def get_current_car_steer(self):
        return self.current_car_erp42.read_steer / 71.0
    def get_current_car_speed(self):
        return self.current_car_erp42.read_speed
    #def get_crrent_kappa(self):
    #    return self.kappa
    #def kappa_ready(self):
    #    return self.kappa_flag
    def readySensor(self):
        return self.scan_flag & self.pose_flag & self.head_flag
    def readyerpspeed(self):
        return self.speed_flag

    def setSensorFlagOff(self):
        self.scan_flag = False
        self.pose_flag = False
        self.head_flag = False
    #    self.ld_flag = False
    #def setSensorFlagOff2(self):
    #    self.speed_flag = False
    #def setSensorFlagOff3(self):
    #    self.kappa_flag = False
def main() :
    print("hello world!")
    rospy.init_node("test")
    #oriHub = sensor_data_communication.sensor_data_communicationer()
    newHub = sensor_data_communicationer()
    rate = rospy.Rate(5)
    while not newHub.readySensor():
        #print("not ready")
        continue
    print("start")
    while not rospy.is_shutdown():
        while not newHub.readySensor():
            continue
        #x1,y1, heading1 = oriHub.get_current_tm_and_heading()
        x2,y2, heading2 = newHub.get_current_tm_and_heading()
        #print("original : ", x1,y1,heading1)
        print("new :" , x2,y2, heading2)
        newHub.setSensorFlagOff()
        rate.sleep()

if __name__ == '__main__':
    main()
